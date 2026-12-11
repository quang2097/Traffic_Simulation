"""Execute the actual notebook cells with tiny data; check portable calibration and C++ use."""
import copy
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from classification_notebook import TrainConfig, TrafficQNetwork, hard_mask, load_schema5_dataset, split_dataset, masked_loss, training_batch, train_live_ddqn
from rl_policy_worker import Policy


def fixture(root):
    root.mkdir()
    rows = []
    for seed in (73,74,75):
        sid = f'run-test-seed-{seed}'
        directory = root/sid;directory.mkdir()
        meta = dict(schema=5,session_id=sid,seed=seed,group_count=4,
                    observation_schema='traffic_queue_class_v1',
                    feature_names=['queue_code','phase','phase_age_s','tr_remaining_s','tg_remaining_s'],
                    Tg_s=5,yellow_s=1,Tr_s=2,min_green_s=1,max_red_s=60,decision_interval_s=1,
                    camera_range_m=73,short_limit_m=17,moderate_limit_m=49,switch_penalty=.5)
        (directory/'metadata.json').write_text(json.dumps(meta),encoding='utf-8')
        for step in range(3):
            obs = np.zeros((4,5),dtype=np.float32);obs[:,3:] = -1
            obs[0,1:3] = [2,step+1];obs[-1,0] = 3
            nxt = obs.copy();nxt[:,2] += 1
            rows.append(dict(schema=5,features_per_group=5,group_count=4,seed=seed,session_id=sid,
                             time=step,next_time=step+1,duration_s=1,observation=obs.reshape(-1).tolist(),
                             next_observation=nxt.reshape(-1).tolist(),queue_code=obs[:,0].tolist(),next_queue_code=nxt[:,0].tolist(),
                             action=4,action_mask=[0,0,0,1,1],next_action_mask=[0,0,0,1,1],reward=-1,
                             terminated=False,truncated=step==2,done=step==2,forced_switch=step==1))
    (root/'transitions.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows),encoding='utf-8')
    return rows


class ClassificationNotebookTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(1)

    def test_data_validation_and_whole_seed_split(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)/'data';rows=fixture(root)
            path = root/'transitions.jsonl'
            original = path.read_text(encoding='utf-8')
            path.write_text(original+original,encoding='utf-8')
            data = load_schema5_dataset(root)
            self.assertEqual(data['audit']['duplicate_rows'],9)
            self.assertEqual(data['audit']['excluded_forced_rows'],3)
            self.assertEqual(len(data['rows']),6)
            split = split_dataset(data)
            sets = [{r['seed'] for r in split[name]} for name in ('train','validation','test')]
            self.assertTrue(all(sets));self.assertFalse(sets[0]&sets[1] or sets[0]&sets[2] or sets[1]&sets[2])
            broken = copy.deepcopy(rows);broken[0]['action']=0
            path.write_text(''.join(json.dumps(r)+'\n' for r in broken),encoding='utf-8')
            with self.assertRaisesRegex(ValueError,'Illegal logged action'):
                load_schema5_dataset(root)
            path.write_text(original,encoding='utf-8')
            meta_path = root/'run-test-seed-74/metadata.json'
            meta = json.loads(meta_path.read_text());meta['camera_range_m']=80
            meta_path.write_text(json.dumps(meta),encoding='utf-8')
            with self.assertRaisesRegex(ValueError,'Mixed camera'):
                load_schema5_dataset(root)

    def test_elapsed_discount_truncation_and_hard_locks(self):
        model = TrafficQNetwork(4,(16,8),1)
        with torch.no_grad():
            for parameter in model.parameters(): parameter.zero_()
            model.val_head.bias.fill_(2)
        state = np.zeros((4,5),dtype=np.float32);state[:,3:] = -1
        state[0,1:3]=[2,2];state[-1,0]=3
        for change in ('tg','yellow','tr','immature','allred','empty'):
            locked=state.copy()
            if change=='tg': locked[0,4]=0
            if change=='yellow': locked[0,1]=1
            if change=='tr': locked[0,1]=0;locked[-1,3]=0
            if change=='immature': locked[0,2]=0
            if change=='allred': locked[:,1]=0
            if change=='empty': locked[:,0]=0
            np.testing.assert_array_equal(model.compute_action_mask(torch.from_numpy(locked.reshape(1,-1))).numpy()[0],[0,0,0,0,1])
            np.testing.assert_array_equal(hard_mask(locked,1),[0,0,0,0,1])
        cfg=TrainConfig(gamma=.9,device='cpu')
        row=dict(observation=state.reshape(-1),next_observation=state.reshape(-1),action=4,reward=0,duration_s=10,
                 terminated=False,truncated=True,action_mask=[0,0,0,0,1],next_action_mask=[0,0,0,0,1])
        _,td,_=masked_loss(model,model,training_batch([row],'cpu',1),cfg,alpha=0)
        expected=torch.nn.functional.smooth_l1_loss(torch.tensor([2.]),torch.tensor([2*.9**10]))
        self.assertAlmostEqual(td.item(),expected.item(),places=6)
        row['terminated']=True
        _,td,_=masked_loss(model,model,training_batch([row],'cpu',1),cfg,alpha=0)
        self.assertAlmostEqual(td.item(),1.5,places=6)

    def test_notebook_top_to_bottom_and_standalone_exports(self):
        notebook=json.loads((ROOT/'training script/train 1232026.ipynb').read_text(encoding='utf-8'))
        with tempfile.TemporaryDirectory() as temporary:
            directory=Path(temporary);dataset=directory/'data';fixture(dataset)
            scope={'__name__':'__main__'}
            import matplotlib
            matplotlib.use('Agg')
            for cell in notebook['cells']:
                if cell['cell_type']!='code' or cell['id'] in ('setup','dependencies'): continue
                source=''.join(cell['source'])
                if cell['id']=='helpers':
                    from sync_classification_notebook import embedded_helpers
                    self.assertEqual(source.rstrip(),embedded_helpers().rstrip())
                if cell['id']=='export-helper':
                    self.assertEqual(source.rstrip(),(ROOT/'scripts/export_notebook_weights.py').read_text(encoding='utf-8').rstrip())
                exec(compile(source,str(ROOT/'training script/train 1232026.ipynb')+':'+cell['id'],'exec'),scope)
                if cell['id']=='configuration':
                    cfg=scope['cfg'];cfg.root_dir=str(dataset);cfg.output_dir=str(directory/'weights')
                    cfg.cql_epochs=2;cfg.cql_batch_size=2;cfg.device='cpu'
                    cfg.cql_validation_interval=0;cfg.show_training_plots=False
                    # A user's saved live switch/budget must not start their
                    # long training run while executing this fixture notebook.
                    scope['RUN_LIVE_TRAINING']=False
                    scope['device']=torch.device('cpu')
            output=directory/'weights'
            self.assertTrue((output/'traffic_policy_bundle.zip').exists())
            report=json.loads((output/'training_report.json').read_text())
            self.assertEqual(report['dataset']['excluded_forced_rows'],3)
            # Keep only a renamed weight: calibration must survive without either sidecar.
            standalone=directory/'standalone';standalone.mkdir()
            (standalone/'model_meta.json').write_text('{"obs_dim":999}',encoding='utf-8')
            state=np.asarray(scope['splits']['train'][0]['observation'],dtype=np.float32)
            for name in ('traffic_policy.pt','traffic_policy.onnx'):
                copied=standalone/('renamed'+Path(name).suffix);copied.write_bytes((output/name).read_bytes())
                policy=Policy(copied)
                self.assertEqual((policy.groups,policy.features,policy.restore_mask),(4,5,511))
                self.assertEqual((policy.timing['camera_range'],policy.timing['short_limit'],policy.timing['moderate_limit']),(73,17,49))
                self.assertEqual(policy.predict(state.tolist(),[0,0,0,0,1]),[0]*4)
            # Exercise live Stage 2 briefly against actual C++ dynamics.
            cfg=scope['cfg'];cfg.online_steps=4;cfg.online_batch_size=2;cfg.project_root=str(ROOT);cfg.online_validation_interval=0
            paths=ROOT/'tests/fixtures/signal-compliance'
            cfg.live_map=str(paths/'custom-map3.png');cfg.live_nodes=str(paths/'seven-lane-routing4.nodes')
            cfg.live_signals=str(paths/'seven-lane-routing4.nodes.signals');cfg.live_groups='0,1,2,3';cfg.online_duration=20
            live=scope['train_live_ddqn'](scope['q_net'],scope['data'],scope['splits'],cfg,scope['reward_scale'])
            self.assertGreater(len(live['ddqn_loss']),0)
            self.assertFalse(set(live['training_seeds']) & {r['seed'] for r in scope['splits']['validation']+scope['splits']['test']})
            # Force a known action for the C++ transport/UI contract, independently of training quality.
            model=scope['q_net']
            with torch.no_grad():
                for parameter in model.parameters(): parameter.zero_()
                model.adv_head.bias[-2]=10
            scope['export_notebook_weights'](model,scope['profiles'],output,state.reshape(1,-1))
            for extension in ('pt','onnx'):
                result=subprocess.run([str(ROOT/'build/practical_policy_runtime_tests.exe'),sys.executable,
                                       str(ROOT/'scripts/rl_policy_worker.py'),str(output/f'traffic_policy.{extension}'),'4','5'],
                                      capture_output=True,text=True,timeout=45)
                self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            # A native Windows child can pass inherited capture-pipe handles to
            # its worker. A file keeps communicate() from waiting on that EOF.
            with tempfile.TemporaryFile(mode='w+',encoding='utf-8') as log:
                result=subprocess.run([str(ROOT/'build/sumo_ui_smoke.exe'),'policy-notebook-native',sys.executable,str(output/'traffic_policy.pt')],
                                      cwd=ROOT/'build',stdout=log,stderr=subprocess.STDOUT,text=True,timeout=60)
                log.seek(0);self.assertEqual(result.returncode,0,log.read())


if __name__=='__main__':
    unittest.main()
