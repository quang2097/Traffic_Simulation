"""Group-order contracts from recorded data through both trainers and deployment."""
import copy
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import torch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
sys.path.insert(0,str(ROOT/'tests'))
from ClassificationNotebookTests import fixture
from classification_notebook import (TrafficQNetwork,TrainConfig,hard_mask,load_schema5_dataset,
                                     split_dataset,train_offline_cql,validate_profile)
from export_notebook_weights import export_notebook_weights
from rl_policy_worker import Policy,merge_embedded_config
from traffic_observations import queue_action_mask
from traffic_rl_env import TrafficLightEnv
from train_traffic_policy import DuelingPolicy,load_dataset


def observation(green=0):
    obs=np.zeros((4,5),dtype=np.float32)
    obs[:,0]=2;obs[:,2]=10;obs[:,3:]=-1;obs[green,1]=2
    return obs


def dataset(root,order):
    rows=fixture(root)
    for p in root.glob('*/metadata.json'):
        meta=json.loads(p.read_text());meta['group_order']=order;p.write_text(json.dumps(meta))
        (p.parent/'camera_groups.csv').write_text('signal_id,group,camera_range_m,camera_width_m\n'+''.join(f'{g+1},{g},73,3.5\n' for g in range(4)))
        for name in ('map.png.signals','network.nodes.signals'):
            (p.parent/name).write_text('TRAFFIC_SIGNALS 9 4\n'+('camera_range_m 73 short_limit_m 17 moderate_limit_m 49\n'*4))
    for row in rows:
        row['group_order']=order
        for key in ('observation','next_observation'):
            obs=np.asarray(row[key]).reshape(4,5);obs[1,0]=2;row[key]=obs.reshape(-1).tolist()
        row['queue_code']=row['observation'][::5];row['next_queue_code']=row['next_observation'][::5]
        mask=[0,1,0,int(order=='free'),1]
        row['action_mask']=mask;row['next_action_mask']=mask
    (root/'transitions.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    return rows


class GroupOrderTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):torch.set_num_threads(1)

    def test_masks_wrap_holes_and_locks(self):
        for order in ('fixed','free'):
            model=TrafficQNetwork(4,(16,),1,order)
            cli=DuelingPolicy(np.zeros(20),np.ones(20),5,1,order)
            for green in range(4):
                obs=observation(green)
                expected=np.ones(5,dtype=bool);expected[green]=False
                if order=='fixed':expected[:4]=False;expected[(green+1)%4]=True
                for x in (model,cli):
                    actual=x.compute_action_mask(torch.from_numpy(obs.reshape(1,-1))).numpy()[0]
                    np.testing.assert_array_equal(actual,expected)
                np.testing.assert_array_equal(hard_mask(obs,1,order),expected)
                np.testing.assert_array_equal(queue_action_mask(obs,order),expected)
            obs=observation();obs[1,1]=-1;obs[1,0]=0
            expected=[0,0,1,0,1] if order=='fixed' else [0,0,1,1,1]
            np.testing.assert_array_equal(hard_mask(obs,1,order),expected)
            np.testing.assert_array_equal(model.compute_action_mask(torch.from_numpy(obs.reshape(1,-1))).numpy()[0],expected)
            obs=observation();obs[1,0]=0
            if order=='fixed':np.testing.assert_array_equal(hard_mask(obs,1,order),[0,0,0,0,1])
            for field,value in ((4,3),(1,1),(2,0)):
                obs=observation();obs[0,field]=value
                np.testing.assert_array_equal(model.compute_action_mask(torch.from_numpy(obs.reshape(1,-1))).numpy()[0],[0,0,0,0,1])
            obs=observation();obs[0,1]=0;obs[1,3]=2
            np.testing.assert_array_equal(hard_mask(obs,1,order),[0,0,0,0,1])

    def test_train_export_and_native_worker_both_orders(self):
        for order in ('free','fixed'):
            with self.subTest(order=order),tempfile.TemporaryDirectory() as temporary:
                root=Path(temporary);dataset(root/'data',order)
                data=load_schema5_dataset(root/'data');_,meta,_=load_dataset(root/'data')
                self.assertEqual(meta['controller']['group_order'],order)
                self.assertEqual(data['meta']['group_order'],order)
                model=TrafficQNetwork(4,(16,),1,order)
                train_offline_cql(model,split_dataset(data),TrainConfig(device='cpu',cql_epochs=1,cql_batch_size=4))
                with torch.no_grad():
                    for p in model.parameters():p.zero_()
                    model.adv_head.bias.copy_(torch.tensor([2.,5.,3.,10.,0.]))
                samples=np.stack([observation(g).reshape(-1) for g in range(4)])
                export_notebook_weights(model,data['meta'],root/'weights',samples)
                for extension in ('pt','onnx'):
                    policy=Policy(root/f'weights/traffic_policy.{extension}')
                    self.assertEqual(policy.timing['group_order'],order)
                    for green in range(4):
                        obs=observation(green)
                        mask=hard_mask(obs,1,order)
                        action=policy.predict(obs.reshape(-1).tolist(),mask.astype(int).tolist())
                        expected=(green+1)%4 if order=='fixed' else (1 if green==3 else 3)
                        self.assertEqual(np.flatnonzero(action).tolist(),[expected])
                expected=1 if order=='fixed' else 3
                command=[str(ROOT/'build/practical_policy_runtime_tests.exe'),sys.executable,
                         str(ROOT/'scripts/rl_policy_worker.py'),str(root/'weights/traffic_policy.pt'),'4','5',str(expected),order]
                result=subprocess.run(command,capture_output=True,text=True,timeout=45)
                self.assertEqual(result.returncode,0,result.stdout+result.stderr)
                wrong=copy.deepcopy(data['meta']);wrong['group_order']='free' if order=='fixed' else 'fixed'
                with self.assertRaisesRegex(ValueError,'group order differs'):
                    export_notebook_weights(model,wrong,root/'wrong',samples)
                # The CLI's independently defined network/export must preserve
                # the same contract, even when copying only the weight file.
                command=[sys.executable,str(ROOT/'scripts/train_traffic_policy.py'),str(root/'data'),
                         '--output',str(root/'cli'),'--updates','1','--batch-size','4','--no-sensor-noise']
                result=subprocess.run(command,capture_output=True,text=True,timeout=90)
                self.assertEqual(result.returncode,0,result.stdout+result.stderr)
                for extension in ('pt','onnx'):
                    isolated=root/'standalone'/f'{order}.{extension}'
                    isolated.parent.mkdir(exist_ok=True)
                    isolated.write_bytes((root/f'cli/traffic_policy.{extension}').read_bytes())
                    policy=Policy(isolated)
                    self.assertEqual(policy.timing['group_order'],order)

    def test_record_real_engine_and_reject_mixed_orders(self):
        fixture_path=ROOT/'tests/fixtures/signal-compliance'
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary)
            for order in ('free','fixed'):
                for seed in (70,71):
                    with TrafficLightEnv(fixture_path/'custom-map3.png',fixture_path/'seven-lane-routing4.nodes',
                                         fixture_path/'seven-lane-routing4.nodes.signals',root/order,
                                         groups='0,1,2,3',group_order=order,duration=8,tg=5,tr=2,yellow=1,
                                         min_green=1,max_red=0,zero_probability=1,max_vehicles=10) as env:
                        _,info=env.reset(seed);self.assertEqual(info['group_order'],order)
                        while not info['done']:
                            _,_,_,_,info=env.step(4);self.assertEqual(info['group_order'],order)
                self.assertEqual(load_schema5_dataset(root/order)['meta']['group_order'],order)
                self.assertEqual(load_dataset(root/order)[1]['controller']['group_order'],order)
            rows=dataset(root/'mixed','fixed')
            directory=next((root/'mixed').glob('*seed-75'))
            meta=json.loads((directory/'metadata.json').read_text());meta['group_order']='free'
            (directory/'metadata.json').write_text(json.dumps(meta))
            for r in rows:
                if r['seed']==75:r['group_order']='free'
            (root/'mixed/transitions.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
            with self.assertRaisesRegex(ValueError,'Mixed camera'):load_schema5_dataset(root/'mixed')
            with self.assertRaisesRegex(ValueError,'Mixed controller'):load_dataset(root/'mixed')

    def test_old_data_and_invalid_order(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary)/'old';fixture(root)
            data=load_schema5_dataset(root);self.assertEqual(data['meta']['group_order'],'free')
            broken=copy.deepcopy(data['meta']);broken['group_order']='random'
            with self.assertRaisesRegex(ValueError,'group_order'):validate_profile(broken)
        embedded=json.dumps(dict(schema=1,algorithm='DuelingDQN',controller={'group_order':'fixed'}))
        with self.assertRaisesRegex(ValueError,'group_order conflicts'):
            merge_embedded_config({'controller':{'group_order':'free'}},embedded)
        merged=merge_embedded_config({'controller':{'camera_range':80}},embedded)
        self.assertEqual(merged['controller'],{'group_order':'fixed','camera_range':80})


if __name__=='__main__':unittest.main()
