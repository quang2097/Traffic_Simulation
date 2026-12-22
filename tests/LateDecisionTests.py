"""Timed-action accounting and green decisions based on post-clearance queues."""
import ast
import copy
import json
import math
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
from classification_notebook import (TrainConfig,TrafficQNetwork,learning_reward,validate_reward_trace,
    load_schema5_dataset,split_dataset,train_live_ddqn,validation_metrics,decision_coverage,restore_policy_weights)
from camera_observations import LATE_CAMERA_SCHEMA,LATE_GROUP_SCHEMA,classified_action_mask,validate_camera_layout
from export_notebook_weights import export_notebook_weights
from rl_policy_worker import Policy
from traffic_rl_env import TrafficLightEnv
from native_runner import native_runner_path
from WaitFairnessTests import fair_fixture


def record(root,late=True,reward="sum_max_wait_v3"):
    with TrafficLightEnv(ROOT/'tests/fixtures/native-camera-groups/map.png',ROOT/'tests/fixtures/native-camera-groups/network.nodes',ROOT/'tests/fixtures/native-camera-groups/network.nodes.signals',root,
            observation_schema='cameras-timed',late_selection=late,reward_profile=reward,duration=40,tg=2,tr=2,yellow=1,min_green=1,
            max_red=0,max_vehicles=1,min_rate=2,max_rate=2,zero_probability=0) as env:
        for seed in (170,171,172):
            _,info=env.reset(seed)
            while not info['done']:
                # Exercise both voluntary holds and after-clearance choices.
                legal=[g for g in range(4) if info['action_mask'][g]]
                action=legal[0] if not info['action_mask'][-1] or (legal and int(info['time'])%4==0) else 4
                _,_,_,_,info=env.step(action)
    return load_schema5_dataset(root)


class LateDecisionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):torch.set_num_threads(1)

    def test_discount_does_not_depend_on_transition_packaging(self):
        def row(trace):return dict(reward=-sum(p[2] for p in trace),duration_s=sum(p[1] for p in trace),reward_trace=trace,reward_discounting='continuous_rate_trace_v1')
        coarse=row([[0,20,20]]);fine=row([[k,1,1] for k in range(20)])
        expected=(.99**20-1)/math.log(.99)
        self.assertAlmostEqual(learning_reward(coarse,.99),-expected)
        self.assertAlmostEqual(learning_reward(coarse,.99),learning_reward(fine,.99))
        first=row([[0,10,10]]);second=row([[0,10,30]])
        combined=row([[0,10,10],[10,10,30]])
        self.assertAlmostEqual(learning_reward(combined,.99),learning_reward(first,.99)+.99**10*learning_reward(second,.99))
        self.assertEqual(learning_reward(combined,1),-40)
        self.assertEqual(combined['reward'],-40)
        broken=copy.deepcopy(combined);broken['reward_trace'][1][0]=9
        with self.assertRaisesRegex(ValueError,'gap|overlap'):validate_reward_trace(broken)

    def test_selection_masks_never_allow_hold_or_skip_clearance(self):
        state=np.zeros((4,6),dtype=np.float32);state[:,3:5]=-1;state[:,2]=20;state[0,3]=0;state[2,0]=1
        model=TrafficQNetwork(4,(16,),1,green_history=True,late_selection=True)
        def check(expected):
            actual=model.compute_action_mask(torch.from_numpy(state.reshape(1,-1))).numpy()[0]
            np.testing.assert_array_equal(actual,expected)
            np.testing.assert_array_equal(actual,classified_action_mask(state[:,:5],1,'free',True))
        check([0,0,1,0,0])
        state[2,0]=0;check([1,0,0,0,0])  # All-empty fallback after completed clearance.
        state[2,0]=1;state[0,3]=.1;check([0,0,0,0,1])
        state[0,3]=-1;state[0,1]=2;state[0,4]=2;check([0,0,0,0,1])

    def test_clamped_signed_notebook_exports_preserve_late_selection(self):
        # Execute only the inference class and exporter, never notebook training
        # or user settings. Cover the exact elapsed-timer variant in the UI.
        path=ROOT/'training script/train_1232026_updated.ipynb'
        book=json.loads(path.read_text(encoding='utf-8'))
        cells={c.get('id'):''.join(c['source']) for c in book['cells']}
        network=next(n for n in ast.parse(cells['helpers']).body if isinstance(n,ast.ClassDef) and n.name=='TrafficQNetwork')
        scope=dict(torch=torch,nn=torch.nn,validate_camera_layout=validate_camera_layout)
        exec(compile(ast.Module(body=[network],type_ignores=[]),str(path),'exec'),scope)
        exec(compile(cells['export-helper'],str(path),'exec'),scope)
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);data=record(root/'data');meta=data['meta']
            model=scope['TrafficQNetwork'](4,(16,),1,'free',meta['camera_layout'],True,True,True).eval()
            self.assertTrue((model.obs_min.reshape(-1)[18:20]==-1).all())
            rows=[r for r in data['rows'] if r['decision_kind']=='select_green']
            samples=np.asarray([r['observation'] for r in rows],dtype=np.float32)
            aged=samples[:1].copy();aged[:,8:16]=300
            aged[:,16:].reshape(-1,4,5)[:,:,1]=300
            aged[:,16:].reshape(-1,4,5)[:,:,4]=300
            samples=np.concatenate((samples,aged))
            scope['export_notebook_weights'](model,meta,root/'weights',samples)
            with torch.inference_mode():expected=model(torch.from_numpy(samples)).numpy()
            for extension in ('pt','onnx'):
                exported=root/f'weights/traffic_policy.{extension}'
                with self.subTest(format=extension):
                    policy=Policy(exported)
                    self.assertEqual(policy.config['input_preprocessing'],'clamped_signed_timers_v1')
                    self.assertTrue(policy.late_selection)
                    if extension=='pt':
                        with torch.inference_mode():actual=policy.model(torch.from_numpy(samples)).numpy()
                    else:actual=policy.model.run(None,{'observation':samples})[0]
                    np.testing.assert_allclose(actual,expected,atol=1e-4,rtol=1e-4)
                    for row in rows:
                        request=policy.predict(row['observation'],row['action_mask'])
                        self.assertEqual(sum(request),1)
                        self.assertTrue(row['action_mask'][request.index(1)])
                    sidecar=Path(str(exported)+'.json');config=json.loads(sidecar.read_text())
                    for invalid in (None,'clamped_timers_v1','clamp_nonnegative_v1','unknown'):
                        sidecar.write_text(json.dumps({**config,'input_preprocessing':invalid}))
                        with self.subTest(preprocessing=invalid),self.assertRaisesRegex(ValueError,'signed controller timer'):
                            Policy(exported)
                    sidecar.write_text(json.dumps({**config,'input_preprocessing':'signed_timers_v1'}))
                    with self.assertRaisesRegex(ValueError,'input_preprocessing conflicts'):Policy(exported)
                    sidecar.unlink()
                    self.assertTrue(Policy(exported).late_selection)

    def test_real_episode_trace_and_new_contract_export(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);data=record(root/'data');meta=data['meta']
            self.assertEqual((meta['schema'],meta['reward_version']),(9,'sum_max_wait_v3'))
            selection=[r for r in data['rows'] if r['decision_kind']=='select_green'];self.assertTrue(selection)
            self.assertTrue(all(not r['action_mask'][-1] for r in selection))
            for r in data['all_rows']:
                validate_reward_trace(r);self.assertEqual(r['delay_reward_components']['mean_wait_penalty'],0)
            coverage=decision_coverage(data['rows']);self.assertEqual(coverage['selection_rows'],len(selection))
            model=TrafficQNetwork(4,(16,),1,'free',meta['camera_layout'],True,True,True)
            metrics=validation_metrics(model,selection,TrainConfig(device='cpu'),1)
            self.assertEqual(metrics['selection_rows'],len(selection));self.assertIsNone(metrics['choice_hold_fraction'])
            samples=np.asarray([r['observation'] for r in selection],dtype=np.float32)
            export_notebook_weights(model,meta,root/'weights',samples)
            for ext in ('pt','onnx'):
                policy=Policy(root/f'weights/traffic_policy.{ext}');self.assertTrue(policy.late_selection)
                self.assertEqual(policy.observation_size,36)
                for r in selection:
                    requests=policy.predict(r['observation'],r['action_mask']);self.assertEqual(sum(requests),1)
                    self.assertTrue(r['action_mask'][requests.index(1)])
            command=[sys.executable,str(ROOT/'scripts/train_traffic_policy.py'),str(root/'data'),'--output',str(root/'cli'),
                     '--updates','1','--batch-size','4','--gamma-per-second','.97','--online-steps','2','--online-duration','8',
                     '--map',str(ROOT/'tests/fixtures/native-camera-groups/map.png'),'--nodes',str(ROOT/'tests/fixtures/native-camera-groups/network.nodes'),'--signals',str(ROOT/'tests/fixtures/native-camera-groups/network.nodes.signals')]
            # A historical dataset can share the reward version yet have a
            # different physical scale. CLI live replay must exclude it too.
            for path in (root/'data').glob('*/metadata.json'):
                recorded=json.loads(path.read_text());recorded['max_wait_scale_s']*=2
                path.write_text(json.dumps(recorded))
            trained=subprocess.run(command,cwd=ROOT,capture_output=True,text=True,timeout=120)
            self.assertEqual(trained.returncode,0,trained.stdout+trained.stderr)
            deployed=Policy(root/'cli/traffic_policy.pt');self.assertTrue(deployed.late_selection)
            self.assertEqual(deployed.config['reward_profile']['max_wait_scale_s'],meta['max_wait_scale_s'])
            self.assertFalse(json.loads((root/'cli/training_report.json').read_text())['validation_reward_matches_live'])

    def test_native_camera_ui_deployment(self):
        binary=native_runner_path(ROOT).with_name('sumo_ui_smoke.exe')
        if not binary.is_file():self.skipTest('Build the optional sumo_ui_smoke target for Native UI deployment checks')
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);data=record(root/'data');meta=data['meta']
            model=TrafficQNetwork(4,(16,),1,'free',meta['camera_layout'],True,True,True)
            export_notebook_weights(model,meta,root/'weights',np.asarray([data['rows'][0]['observation']],dtype=np.float32))
            result=subprocess.run([str(binary),'policy-cameras',sys.executable,str(root/'weights/traffic_policy.pt')],cwd=binary.parent,capture_output=True,text=True,timeout=90)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)

    def test_upgrade_old_weights_and_do_not_replay_old_decisions(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);data=record(root/'old',False,'mean_max_wait_v2');meta=data['meta']
            old=TrafficQNetwork(4,(16,),1,'free',meta['camera_layout'],True,True)
            export_notebook_weights(old,meta,root/'old-weights',np.asarray([data['rows'][0]['observation']],dtype=np.float32))
            model=TrafficQNetwork(4,(16,),1,'free',meta['camera_layout'],True,True)
            restore_policy_weights(model,root/'old-weights/traffic_policy.pt',meta)
            cfg=TrainConfig(device='cpu',online_steps=2,online_duration=8,online_batch_size=2,project_root=str(ROOT),output_dir=str(root/'live'),
                live_map=str(ROOT/'tests/fixtures/native-camera-groups/map.png'),live_nodes=str(ROOT/'tests/fixtures/native-camera-groups/network.nodes'),live_signals=str(ROOT/'tests/fixtures/native-camera-groups/network.nodes.signals'))
            history=train_live_ddqn(model,data,split_dataset(data),cfg,1)
            self.assertTrue(model.late_selection);self.assertEqual(len(history['ddqn_loss']),2)
            self.assertFalse(history['offline_replay_enabled']);self.assertEqual(history['dataset_reward']['controller_mode'],'committed_v1')
            self.assertEqual(data['meta']['schema'],9)
            again=train_live_ddqn(model,data,split_dataset(data),cfg,1)
            self.assertFalse(again['offline_replay_enabled'])

    def test_both_notebooks_accept_new_decisions(self):
        import matplotlib
        matplotlib.use('Agg',force=True)
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);record(root/'data')
            for index,name in enumerate(('train 1232026.ipynb','train 1232026 colab.ipynb')):
                with self.subTest(notebook=name):
                    nb=json.loads((ROOT/'training script'/name).read_text(encoding='utf-8'));cells={c.get('id'):''.join(c['source']) for c in nb['cells']}
                    module=types.ModuleType(f'late_notebook_{index}');sys.modules[module.__name__]=module
                    try:
                        exec(compile(cells['helpers'],name,'exec'),module.__dict__)
                        values={'ROOT_DIR':str(root/'data'),'OUTPUT_DIR':str(root/f'nb-{index}'),'CQL_EPOCHS':1,'CQL_BATCH_SIZE':4,
                                'ONLINE_STEPS':0,'RESUME_WEIGHTS':'','RUN_LIVE_TRAINING':False,'VALIDATION_ENABLED':False,
                                'SHOW_TRAINING_PLOTS':False,'USE_GPU':False}
                        for key in ('configuration-files','configuration-offline','configuration-live','configuration'):
                            if key not in cells:continue
                            config=ast.parse(cells[key])
                            for n in config.body:
                                if isinstance(n,ast.Assign) and len(n.targets)==1 and isinstance(n.targets[0],ast.Name) and n.targets[0].id in values:n.value=ast.Constant(values[n.targets[0].id])
                            exec(compile(ast.fix_missing_locations(config),name,'exec'),module.__dict__)
                        module.cfg.hidden_dims=(16,)
                        for key in ('dataset','network','training','diagnostics','export-helper','export'):exec(compile(cells[key],name,'exec'),module.__dict__)
                        self.assertTrue(Policy(root/f'nb-{index}/traffic_policy.pt').late_selection)
                        if index==0:
                            module.RUN_LIVE_TRAINING=True
                            module.cfg.resume_weights=str(root/'nb-0/traffic_policy.pt');module.cfg.output_dir=str(root/'resumed')
                            module.cfg.cql_epochs=0;module.cfg.online_steps=2;module.cfg.online_duration=8;module.cfg.online_batch_size=2
                            module.cfg.project_root=str(ROOT);module.cfg.live_map=str(ROOT/'tests/fixtures/native-camera-groups/map.png')
                            module.cfg.live_nodes=str(ROOT/'tests/fixtures/native-camera-groups/network.nodes');module.cfg.live_signals=str(ROOT/'tests/fixtures/native-camera-groups/network.nodes.signals')
                            exec(compile(cells['network'],name,'exec'),module.__dict__)
                            exec(compile(cells['training'],name,'exec'),module.__dict__)
                            self.assertEqual(module.cql_hist['td_loss'],[]);self.assertEqual(len(module.ddqn_hist['ddqn_loss']),2)

                    finally:sys.modules.pop(module.__name__,None)


if __name__=='__main__':unittest.main()
