"""Schema-8 reward integrity, green-history inference and notebook compatibility."""
import ast
import copy
import json
import subprocess
import sys
import tempfile
import types
import unittest
from pathlib import Path
import numpy as np
import torch
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'));sys.path.insert(0,str(ROOT/'tests'))
from ClassificationNotebookTests import fixture
from CameraTimingTests import timed_fixture
from camera_observations import GREEN_CAMERA_SCHEMA,GREEN_GROUP_SCHEMA,camera_feature_names
from classification_notebook import TrafficQNetwork,TrainConfig,load_schema5_dataset,split_dataset,train_live_ddqn
from export_notebook_weights import export_notebook_weights
from rl_policy_worker import Policy
from traffic_rl_env import TrafficLightEnv


def fair_fixture(root,cameras=True):
    layout=timed_fixture(root) if cameras else (fixture(root) and [])
    for p in root.glob('*/metadata.json'):
        m=json.loads(p.read_text());m.update(schema=8,fairness_features=True,reward_version='max_wait_v1',
            max_wait_threshold_s=60,max_wait_penalty_weight=1,max_wait_penalty_curve='squared_excess',green_history_rule='since_last_green_start',
            observation_schema=GREEN_CAMERA_SCHEMA if cameras else GREEN_GROUP_SCHEMA,features_per_group=5 if cameras else 6)
        m['feature_names']=camera_feature_names(layout,4,True,True) if cameras else m['feature_names']+['time_since_green_s']
        if cameras:m['observation_size']=2*len(layout)+20
        p.write_text(json.dumps(m))
    rows=[json.loads(s) for s in (root/'transitions.jsonl').read_text().splitlines()]
    for r in rows:
        r['schema']=8;r['features_per_group']=5 if cameras else 6
        for prefix,key,time in (('','observation',r['time']),('next_','next_observation',r['next_time'])):
            x=np.asarray(r[key]);offset=2*len(layout) if cameras else 0;width=4 if cameras else 5
            states=x[offset:].reshape(4,width)
            r[key]=np.concatenate((x[:offset],np.concatenate((states,np.full((4,1),time)),axis=1).reshape(-1))).tolist()
            r[prefix+'time_since_green_s']=[time]*4;r[prefix+'last_green_at_s']=[0,-1,-1,-1]
            r[prefix+'current_max_stop_s']=120+time
        r['reward_components']=dict(stopped_vehicle_seconds=-r['reward'],max_wait_penalty=.5,switch_penalty=0)
        r['reward']-=.5;r['max_wait_penalty_delta']=.5
    (root/'transitions.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    return layout


class WaitFairnessTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):torch.set_num_threads(1)

    def test_models_exports_and_reward_validation(self):
        for cameras in (True,False):
            with self.subTest(cameras=cameras),tempfile.TemporaryDirectory() as temporary:
                root=Path(temporary);layout=fair_fixture(root/'data',cameras);data=load_schema5_dataset(root/'data')
                model=TrafficQNetwork(4,(16,),1,'free',layout,cameras,True);self.assertEqual(model.obs_dim,32 if cameras else 24)
                obs=np.asarray(data['rows'][0]['observation'],dtype=np.float32);other=obs.copy()
                if cameras:other[2*len(layout):].reshape(4,5)[:,-1]+=80
                else:other.reshape(4,6)[:,-1]+=80
                inputs=torch.from_numpy(np.stack((obs,other)))
                with torch.no_grad():
                    self.assertFalse(torch.allclose(model.trunk(inputs/model.obs_scale)[0],model.trunk(inputs/model.obs_scale)[1]))
                    np.testing.assert_array_equal(model.compute_action_mask(inputs)[0],model.compute_action_mask(inputs)[1])
                    locked=inputs.clone()
                    if cameras:locked[:,2*len(layout):].reshape(2,4,5)[:,0,3]=3
                    else:locked.reshape(2,4,6)[:,0,4]=3
                    self.assertTrue((model.compute_action_mask(locked)[:,:-1]==0).all())
                    for p in model.parameters():p.zero_()
                    model.adv_head.bias.copy_(torch.tensor([2.,5.,3.,10.,0.]))
                export_notebook_weights(model,data['meta'],root/'weights',inputs.numpy())
                for ext in ('pt','onnx'):
                    policy=Policy(root/f'weights/traffic_policy.{ext}');self.assertTrue(policy.green_history)
                    self.assertEqual(policy.observation_size,model.obs_dim)
                    self.assertEqual(np.flatnonzero(policy.predict(obs.tolist(),[0,1,1,1,1])).tolist(),[3])
                result=subprocess.run([str(ROOT/'build/practical_policy_runtime_tests.exe'),sys.executable,str(ROOT/'scripts/rl_policy_worker.py'),
                    str(root/'weights/traffic_policy.pt'),'4','5' if cameras else '6','3','free'],capture_output=True,text=True,timeout=45)
                self.assertEqual(result.returncode,0,result.stdout+result.stderr)
                path=root/'data/transitions.jsonl';rows=[json.loads(s) for s in path.read_text().splitlines()]
                rows[0]['reward']-=1;path.write_text(''.join(json.dumps(r)+'\n' for r in rows))
                with self.assertRaisesRegex(ValueError,'reward breakdown'):load_schema5_dataset(root/'data')

    def test_default_live_recording_penalty_and_clock_reset(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary)
            with TrafficLightEnv(ROOT/'tests/fixtures/native-camera-groups/map.png',ROOT/'tests/fixtures/native-camera-groups/network.nodes',ROOT/'tests/fixtures/native-camera-groups/network.nodes.signals',root/'data',
                    observation_schema='cameras-timed',duration=120,tr=2,yellow=1,min_green=1,max_red=0,
                    max_vehicles=10,min_rate=2,max_rate=2,zero_probability=0) as env:
                for seed in (70,71):
                    obs,info=env.reset(seed);self.assertEqual(obs.size,36)
                    self.assertEqual(info['current_max_stop_s'],0);self.assertEqual(info['time_since_green_s'],[0]*4)
                    while not info['done']:obs,_,_,_,info=env.step(4)
                    self.assertGreater(info['current_max_stop_s'],60)
                    self.assertGreater(info['max_wait_penalty_total'],0)
            data=load_schema5_dataset(root/'data');self.assertEqual(data['meta']['schema'],8)
            self.assertTrue(any(r['reward_components']['max_wait_penalty']>0 for r in data['all_rows']))
            layout=data['meta']['camera_layout'];model=TrafficQNetwork(4,(16,),1,'free',layout,True,True)
            cfg=TrainConfig(device='cpu',online_steps=1,online_duration=8,online_batch_size=2,project_root=str(ROOT),output_dir=str(root/'live'),
                live_map=str(ROOT/'tests/fixtures/native-camera-groups/map.png'),live_nodes=str(ROOT/'tests/fixtures/native-camera-groups/network.nodes'),live_signals=str(ROOT/'tests/fixtures/native-camera-groups/network.nodes.signals'))
            history=train_live_ddqn(model,data,split_dataset(data),cfg,1);self.assertEqual(len(history['ddqn_loss']),1)
            samples=np.asarray([r['observation'] for r in data['rows'][:4]],dtype=np.float32)
            export_notebook_weights(model,data['meta'],root/'weights',samples)
            result=subprocess.run([str(ROOT/'build/sumo_ui_smoke.exe'),'policy-cameras',sys.executable,str(root/'weights/traffic_policy.pt')],
                                  cwd=ROOT/'build',capture_output=True,text=True,timeout=60)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)

    def test_both_notebooks_and_cli_train_new_formats(self):
        import matplotlib
        matplotlib.use('Agg',force=True)
        for index,name in enumerate(('train 1232026.ipynb','train 1232026 colab.ipynb')):
            for cameras in (True,False):
                with self.subTest(notebook=name,cameras=cameras),tempfile.TemporaryDirectory() as temporary:
                    root=Path(temporary);fair_fixture(root/'data',cameras)
                    nb=json.loads((ROOT/'training script'/name).read_text(encoding='utf-8'));cells={c.get('id'):''.join(c['source']) for c in nb['cells']}
                    module=types.ModuleType(f'fair_notebook_{index}_{cameras}');sys.modules[module.__name__]=module
                    try:
                        exec(compile(cells['helpers'],name,'exec'),module.__dict__)
                        config=ast.parse(cells['configuration']);values={'ROOT_DIR':str(root/'data'),'OUTPUT_DIR':str(root/'weights'),
                            'CQL_EPOCHS':1,'CQL_BATCH_SIZE':4,'ONLINE_STEPS':0}
                        for node in config.body:
                            if isinstance(node,ast.Assign) and len(node.targets)==1 and isinstance(node.targets[0],ast.Name) and node.targets[0].id in values:
                                node.value=ast.Constant(values[node.targets[0].id])
                        exec(compile(ast.fix_missing_locations(config),name,'exec'),module.__dict__);module.cfg.hidden_dims=(16,)
                        for key in ('dataset','network','training','diagnostics','export-helper','export'):
                            exec(compile(cells[key],name,'exec'),module.__dict__)
                        self.assertTrue(module.q_net.green_history)
                        self.assertTrue(Policy(root/'weights/traffic_policy.pt').green_history)
                    finally:sys.modules.pop(module.__name__,None)
                    if index==0:
                        result=subprocess.run([sys.executable,str(ROOT/'scripts/train_traffic_policy.py'),str(root/'data'),'--output',str(root/'cli'),
                            '--updates','1','--batch-size','2'],capture_output=True,text=True,timeout=90)
                        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
                        self.assertTrue(Policy(root/'cli/traffic_policy.pt').green_history)


if __name__=='__main__':unittest.main()
