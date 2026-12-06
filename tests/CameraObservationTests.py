"""Separate camera classes: dataset -> both trainers -> weights -> C++ and UI."""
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
from camera_observations import camera_feature_names,camera_group_observation
from classification_notebook import TrafficQNetwork,TrainConfig,load_schema5_dataset,split_dataset,train_offline_cql,train_live_ddqn,hard_mask
from export_notebook_weights import export_notebook_weights
from rl_policy_worker import Policy
from traffic_rl_env import TrafficLightEnv
from train_traffic_policy import load_dataset,batch_tensors


def camera_fixture(root,order='free'):
    rows=fixture(root)
    layout=[{'signal_id':i+11,'group':g} for i,g in enumerate((0,0,0,1,2,3))]
    for p in root.glob('*/metadata.json'):
        meta=json.loads(p.read_text());meta.update(schema=6,group_order=order,features_per_group=4,camera_count=6,
            observation_size=22,camera_layout=layout,observation_schema='traffic_queue_cameras_v1',feature_names=camera_feature_names(layout,4))
        p.write_text(json.dumps(meta))
        (p.parent/'camera_groups.csv').write_text('signal_id,group,camera_range_m,camera_width_m\n'+''.join(f"{c['signal_id']},{c['group']},73,3.5\n" for c in layout))
        for name in ('map.png.signals','network.nodes.signals'):(p.parent/name).write_text('camera_range_m 73 short_limit_m 17 moderate_limit_m 49\n'*6)
    for row in rows:
        row.update(schema=6,features_per_group=4,camera_count=6,group_order=order)
        for key,prefix in (('observation',''),('next_observation','next_')):
            old=np.asarray(row[key]).reshape(4,5);codes=[1,3,1,2,1,3]
            row[key]=codes+old[:,1:].reshape(-1).tolist();row[prefix+'camera_queue_code']=codes
            row[prefix+'queue_code']=[3,2,1,3]
        row['action_mask']=row['next_action_mask']=[0,1,0 if order=='fixed' else 1,0 if order=='fixed' else 1,1]
    (root/'transitions.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    return layout


class CameraObservationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):torch.set_num_threads(1)

    def test_distinct_patterns_masks_and_layout_validation(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary)/'data';layout=camera_fixture(root);data=load_schema5_dataset(root)
            obs=np.asarray(data['rows'][0]['observation'],dtype=np.float32);other=obs.copy();other[:3]=[3,3,2]
            np.testing.assert_array_equal(camera_group_observation(obs,4,layout),camera_group_observation(other,4,layout))
            model=TrafficQNetwork(4,(16,),1,'free',layout)
            self.assertEqual(model.obs_dim,22);self.assertEqual(model.act_dim,5)
            with torch.no_grad():
                first=model.trunk[0](torch.from_numpy(np.stack([obs,other]))/model.obs_scale)
            self.assertFalse(torch.allclose(first[0],first[1]),'Independent cameras never reach the network')
            np.testing.assert_array_equal(hard_mask(obs,1,'free',layout,4),[0,1,1,1,1])
            fixed=TrafficQNetwork(4,(16,),1,'fixed',layout)
            np.testing.assert_array_equal(fixed.compute_action_mask(torch.from_numpy(obs[None])).numpy()[0],[0,1,0,0,1])
            empty=obs.copy();empty[3]=0
            np.testing.assert_array_equal(fixed.compute_action_mask(torch.from_numpy(empty[None])).numpy()[0],[0,0,0,0,1])
            _,meta,_=load_dataset(root);self.assertEqual(meta['camera_layout'],layout)
            batch_tensors(data['rows'],'cpu',np.random.default_rng(1),73,layout,4)
            p=next(root.glob('*/metadata.json'));meta=json.loads(p.read_text());meta['camera_layout'][0]['group']=1;p.write_text(json.dumps(meta))
            with self.assertRaisesRegex(ValueError,'Camera CSV mapping'):load_schema5_dataset(root)

    def test_train_and_export_both_orders(self):
        for order in ('free','fixed'):
            with self.subTest(order=order),tempfile.TemporaryDirectory() as temporary:
                root=Path(temporary);layout=camera_fixture(root/'data',order);data=load_schema5_dataset(root/'data')
                model=TrafficQNetwork(4,(16,),1,order,layout)
                train_offline_cql(model,split_dataset(data),TrainConfig(device='cpu',cql_epochs=1,cql_batch_size=4))
                with torch.no_grad():
                    for p in model.parameters():p.zero_()
                    model.adv_head.bias.copy_(torch.tensor([2.,5.,3.,10.,0.]))
                sample=np.asarray([r['observation'] for r in data['rows'][:4]],dtype=np.float32)
                export_notebook_weights(model,data['meta'],root/'weights',sample)
                expected=1 if order=='fixed' else 3
                for ext in ('pt','onnx'):
                    isolated=root/f'alone/model.{ext}';isolated.parent.mkdir(exist_ok=True);isolated.write_bytes((root/f'weights/traffic_policy.{ext}').read_bytes())
                    policy=Policy(isolated);self.assertEqual(policy.observation_size,22);self.assertEqual(policy.camera_layout,layout)
                    action=policy.predict(sample[0].tolist(),[0,1,1,1,1]);self.assertEqual(np.flatnonzero(action).tolist(),[expected])
                command=[str(ROOT/'build/practical_policy_runtime_tests.exe'),sys.executable,str(ROOT/'scripts/rl_policy_worker.py'),str(root/'weights/traffic_policy.pt'),'4','4',str(expected),order]
                result=subprocess.run(command,capture_output=True,text=True,timeout=45);self.assertEqual(result.returncode,0,result.stdout+result.stderr)
                result=subprocess.run([sys.executable,str(ROOT/'scripts/train_traffic_policy.py'),str(root/'data'),'--output',str(root/'cli'),'--updates','1','--batch-size','4'],capture_output=True,text=True,timeout=90)
                self.assertEqual(result.returncode,0,result.stdout+result.stderr);self.assertEqual(Policy(root/'cli/traffic_policy.pt').camera_layout,layout)

    def test_real_record_append_live_training_and_ui(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary)
            for seed in (70,71):
                with TrafficLightEnv(ROOT/'Map/hallo.png',ROOT/'Map/hallo.nodes',ROOT/'Map/hallo.nodes.signals',root/'data',
                    observation_schema='cameras',duration=8,tg=5,tr=2,yellow=1,min_green=1,max_red=0,zero_probability=1,
                    camera_range=73,short_limit=17,moderate_limit=49) as env:
                    obs,info=env.reset(seed);self.assertEqual(obs.shape,(24,));self.assertEqual(len(info['camera_layout']),8)
                    while not info['done']:obs,_,_,_,info=env.step(4)
            data=load_schema5_dataset(root/'data');meta=data['meta'];model=TrafficQNetwork(4,(16,),1,'free',meta['camera_layout'])
            cfg=TrainConfig(device='cpu',online_steps=2,online_duration=8,online_batch_size=2,project_root=str(ROOT),output_dir=str(root/'live'),
                live_map=str(ROOT/'Map/hallo.png'),live_nodes=str(ROOT/'Map/hallo.nodes'),live_signals=str(ROOT/'Map/hallo.nodes.signals'))
            history=train_live_ddqn(model,data,split_dataset(data),cfg,1);self.assertEqual(len(history['ddqn_loss']),2)
            samples=np.asarray([r['observation'] for r in data['rows'][:4]],dtype=np.float32)
            export_notebook_weights(model,meta,root/'weights',samples)
            command=[str(ROOT/'build/sumo_ui_smoke.exe'),'policy-cameras',sys.executable,str(root/'weights/traffic_policy.pt')]
            result=subprocess.run(command,cwd=ROOT/'build',capture_output=True,text=True,timeout=60)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)

    def test_notebooks_are_self_contained(self):
        for name in ('train 1232026.ipynb','train 1232026 colab.ipynb'):
            nb=json.loads((ROOT/'training script'/name).read_text(encoding='utf-8'));cells={c.get('id'):''.join(c['source']) for c in nb['cells']}
            self.assertNotIn('from camera_observations import',cells['helpers'])
            self.assertIn("profiles.get('camera_layout')",cells['network'])
            for c in nb['cells']:
                if c['cell_type']=='code':ast.parse(''.join(c['source']))

    def test_notebook_training_cells(self):
        import matplotlib
        matplotlib.use('Agg',force=True)
        for index,name in enumerate(('train 1232026.ipynb','train 1232026 colab.ipynb')):
            with self.subTest(notebook=name),tempfile.TemporaryDirectory() as temporary:
                root=Path(temporary);camera_fixture(root/'data')
                nb=json.loads((ROOT/'training script'/name).read_text(encoding='utf-8'));cells={c.get('id'):''.join(c['source']) for c in nb['cells']}
                module=types.ModuleType(f'camera_notebook_{index}');sys.modules[module.__name__]=module
                try:
                    exec(compile(cells['helpers'],name,'exec'),module.__dict__)
                    config=ast.parse(cells['configuration'])
                    replacements={'ROOT_DIR':str(root/'data'),'OUTPUT_DIR':str(root/'weights'),'CQL_EPOCHS':1,'CQL_BATCH_SIZE':4,'ONLINE_STEPS':0}
                    for node in config.body:
                        if isinstance(node,ast.Assign) and len(node.targets)==1 and isinstance(node.targets[0],ast.Name) and node.targets[0].id in replacements:
                            node.value=ast.Constant(replacements[node.targets[0].id])
                    exec(compile(ast.fix_missing_locations(config),name,'exec'),module.__dict__)
                    module.cfg.hidden_dims=(16,)
                    for key in ('dataset','network','training','diagnostics','export-helper','export'):
                        exec(compile(cells[key],name,'exec'),module.__dict__)
                    self.assertEqual(module.cfg.obs_dim,22)
                    self.assertEqual(Policy(root/'weights/traffic_policy.pt').observation_size,22)
                finally:
                    sys.modules.pop(module.__name__,None)


if __name__=='__main__':unittest.main()
