"""Timed camera observations from recording through notebook training and deployment."""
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
from CameraObservationTests import camera_fixture
from camera_observations import TIMED_CAMERA_SCHEMA,camera_feature_names,camera_group_observation
from classification_notebook import TrafficQNetwork,TrainConfig,load_schema5_dataset,split_dataset,train_live_ddqn
from export_notebook_weights import export_notebook_weights
from rl_policy_worker import Policy
from traffic_rl_env import TrafficLightEnv


def timed_fixture(root,order='free'):
    layout=camera_fixture(root,order)
    for p in root.glob('*/metadata.json'):
        meta=json.loads(p.read_text());meta.update(schema=7,observation_schema=TIMED_CAMERA_SCHEMA,features_per_camera=2,
            observation_size=2*len(layout)+16,feature_names=camera_feature_names(layout,4,True));p.write_text(json.dumps(meta))
    rows=[json.loads(s) for s in (root/'transitions.jsonl').read_text().splitlines()]
    for row in rows:
        row['schema']=7
        for prefix,key,time in (('','observation',row['time']),('next_','next_observation',row['next_time'])):
            row[key]=row[key][:len(layout)]+[time]*len(layout)+row[key][len(layout):]
            row[prefix+'camera_queue_age_s']=[time]*len(layout)
            row[prefix+'camera_queue_changed_at_s']=[0]*len(layout)
    (root/'transitions.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    return layout


class CameraTimingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):torch.set_num_threads(1)

    def test_ages_reach_network_masks_and_exports(self):
        for order in ('free','fixed'):
            with self.subTest(order=order),tempfile.TemporaryDirectory() as temporary:
                root=Path(temporary);layout=timed_fixture(root/'data',order);data=load_schema5_dataset(root/'data')
                model=TrafficQNetwork(4,(16,),1,order,layout,True);self.assertEqual(model.obs_dim,28)
                obs=np.asarray(data['rows'][0]['observation'],dtype=np.float32);older=obs.copy();older[6:12]+=20
                np.testing.assert_array_equal(camera_group_observation(obs,4,layout),camera_group_observation(older,4,layout))
                with torch.no_grad():
                    inputs=torch.from_numpy(np.stack((obs,older)))
                    self.assertFalse(torch.allclose(model.trunk(inputs/model.obs_scale)[0],model.trunk(inputs/model.obs_scale)[1]))
                    np.testing.assert_array_equal(model.compute_action_mask(inputs)[0],model.compute_action_mask(inputs)[1])
                    for p in model.parameters():p.zero_()
                    model.adv_head.bias.copy_(torch.tensor([2.,5.,3.,10.,0.]))
                export_notebook_weights(model,data['meta'],root/'weights',np.stack((obs,older)))
                for ext in ('pt','onnx'):
                    policy=Policy(root/f'weights/traffic_policy.{ext}');self.assertTrue(policy.camera_timing)
                    self.assertEqual(policy.observation_size,28)
                    negative=obs.copy();negative[6]=-1
                    with self.assertRaisesRegex(ValueError,'nonnegative'):policy.predict(negative.tolist(),[0,1,1,1,1])
                expected=1 if order=='fixed' else 3
                args=[str(ROOT/'build/practical_policy_runtime_tests.exe'),sys.executable,str(ROOT/'scripts/rl_policy_worker.py'),
                      str(root/'weights/traffic_policy.pt'),'4','4',str(expected),order]
                result=subprocess.run(args,capture_output=True,text=True,timeout=45)
                self.assertEqual(result.returncode,0,result.stdout+result.stderr)
                p=root/'data/transitions.jsonl';rows=[json.loads(x) for x in p.read_text().splitlines()]
                rows[0]['camera_queue_changed_at_s'][0]=rows[0]['time']+1
                p.write_text(''.join(json.dumps(r)+'\n' for r in rows))
                with self.assertRaisesRegex(ValueError,'queue-state ages'):load_schema5_dataset(root/'data')

    def test_real_recording_live_training_and_ui(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary)
            for seed in (70,71):
                with TrafficLightEnv(ROOT/'Map/hallo.png',ROOT/'Map/hallo.nodes',ROOT/'Map/hallo.nodes.signals',root/'data',
                    observation_schema='cameras-timed',duration=8,tg=5,tr=2,yellow=1,min_green=1,max_red=0,zero_probability=1,
                    camera_range=73,short_limit=17,moderate_limit=49) as env:
                    obs,info=env.reset(seed);self.assertEqual(obs.shape,(32,));self.assertEqual(obs[8:16].tolist(),[0]*8)
                    while not info['done']:obs,_,_,_,info=env.step(4)
                    np.testing.assert_allclose(obs[8:16],info['time'])
                    self.assertTrue((Path(info['directory'])/'camera_queue_changes.csv').is_file())
            data=load_schema5_dataset(root/'data');meta=data['meta'];model=TrafficQNetwork(4,(16,),1,'free',meta['camera_layout'],True)
            cfg=TrainConfig(device='cpu',online_steps=2,online_duration=8,online_batch_size=2,project_root=str(ROOT),output_dir=str(root/'live'),
                live_map=str(ROOT/'Map/hallo.png'),live_nodes=str(ROOT/'Map/hallo.nodes'),live_signals=str(ROOT/'Map/hallo.nodes.signals'))
            history=train_live_ddqn(model,data,split_dataset(data),cfg,1);self.assertEqual(len(history['ddqn_loss']),2)
            samples=np.asarray([r['observation'] for r in data['rows'][:4]],dtype=np.float32)
            export_notebook_weights(model,meta,root/'weights',samples)
            result=subprocess.run([str(ROOT/'build/sumo_ui_smoke.exe'),'policy-cameras',sys.executable,str(root/'weights/traffic_policy.pt')],
                                  cwd=ROOT/'build',capture_output=True,text=True,timeout=60)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            result=subprocess.run([sys.executable,str(ROOT/'scripts/train_traffic_policy.py'),str(root/'data'),'--output',str(root/'cli'),
                                   '--updates','1','--batch-size','2'],capture_output=True,text=True,timeout=90)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            self.assertEqual(Policy(root/'cli/traffic_policy.pt').observation_size,32)
            # The evaluator must use the same timed cameras and automatic group mapping.
            result=subprocess.run([sys.executable,str(ROOT/'scripts/evaluate_traffic_policy.py'),str(root/'weights/traffic_policy.pt'),
                                   '--map',str(ROOT/'Map/hallo.png'),'--nodes',str(ROOT/'Map/hallo.nodes'),
                                   '--signals',str(ROOT/'Map/hallo.nodes.signals'),'--seeds','10001','--duration','8',
                                   '--max-vehicles','10','--zero-probability','1','--output',str(root/'evaluation')],
                                  capture_output=True,text=True,timeout=90)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            import csv
            with (root/'evaluation/comparison.csv').open() as stream:comparison=list(csv.DictReader(stream))
            self.assertEqual({r['controller'] for r in comparison},{'model','fixed_green'})
            self.assertTrue(all('voluntary_holds' in r and 'switch_requests' in r for r in comparison))

    def test_both_notebooks_train_timed_data(self):
        import matplotlib
        matplotlib.use('Agg',force=True)
        for index,name in enumerate(('train 1232026.ipynb','train 1232026 colab.ipynb')):
            with self.subTest(notebook=name),tempfile.TemporaryDirectory() as temporary:
                root=Path(temporary);timed_fixture(root/'data');nb=json.loads((ROOT/'training script'/name).read_text(encoding='utf-8'))
                cells={c.get('id'):''.join(c['source']) for c in nb['cells']}
                module=types.ModuleType(f'timed_notebook_{index}');sys.modules[module.__name__]=module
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
                    self.assertTrue(module.q_net.camera_timing);self.assertEqual(Policy(root/'weights/traffic_policy.pt').observation_size,28)
                finally:sys.modules.pop(module.__name__,None)


if __name__=='__main__':unittest.main()
