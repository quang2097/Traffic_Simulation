"""Greedy simulator validation, reserved seeds and checkpoint selection."""
import contextlib
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
import torch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'));sys.path.insert(0,str(ROOT/'tests'))
from classification_notebook import (TrainConfig,LiveEpisodeSampler,TrafficQNetwork,evaluate_live_policy,
    live_validation_seeds,load_schema5_dataset,split_dataset,train_live_ddqn,make_cql_traffic_validator)
from local_notebook_configuration import configuration_cells
from GroupOrderTests import dataset

FIXTURE=ROOT/'tests/fixtures/signal-compliance'


class LiveValidationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):torch.set_num_threads(1)

    def cfg(self,root):
        return TrainConfig(device='cpu',output_dir=str(root/'model'),project_root=str(ROOT),
            live_map=str(FIXTURE/'custom-map3.png'),live_nodes=str(FIXTURE/'seven-lane-routing4.nodes'),
            live_signals=str(FIXTURE/'seven-lane-routing4.nodes.signals'),live_groups='0,1,2,3',
            online_steps=3,online_duration=4.,online_batch_size=2,online_seed=321,
            online_min_vehicles=2,online_max_vehicles=7,online_min_rate=.3,online_max_rate=.8,
            online_rate_change_min=.5,online_rate_change_max=1.5,online_zero_probability=0,
            online_validation_interval=2,online_validation_seeds=(10001,),
            online_validation_duration=4.,online_validation_max_vehicles=3)

    def test_seed_isolation_validation_and_reservation(self):
        cfg=TrainConfig(online_validation_interval=2,online_validation_seeds='10001,10002')
        split=dict(train=[{'seed':73}],test=[{'seed':75}],validation=[{'seed':74}])
        self.assertEqual(live_validation_seeds(cfg,split),(10001,10002))
        for invalid in ('73','75','1,1','x','',(-1,),([1],)):
            cfg.online_validation_seeds=invalid
            with self.subTest(seeds=invalid),self.assertRaises(ValueError):live_validation_seeds(cfg,split)
        cfg.online_validation_seeds=(10001,);cfg.online_randomize_seed=False;cfg.online_seed=10001
        with self.assertRaisesRegex(ValueError,'validation/test'):LiveEpisodeSampler(cfg,(),{10001})
        # Reserve the first candidate a sampler would otherwise choose.
        cfg.online_randomize_seed=True;cfg.online_seed=42
        candidate=LiveEpisodeSampler(cfg).next()['seed']
        sampler=LiveEpisodeSampler(cfg,(),{candidate})
        self.assertNotEqual(sampler.next()['seed'],candidate)

    def test_map_scale_is_forwarded_to_cql_live_and_greedy_native_runs(self):
        class CapturedEnvironment(RuntimeError): pass
        with tempfile.TemporaryDirectory() as temporary,contextlib.redirect_stdout(io.StringIO()):
            root=Path(temporary);dataset(root/'data','free')
            data=load_schema5_dataset(root/'data');split=split_dataset(data)
            cfg=self.cfg(root);cfg.live_meters_per_pixel=.08
            cfg.cql_validation_interval=1;cfg.online_validation_interval=0;cfg.online_steps=1
            model=TrafficQNetwork(4,(16,),1,'free');calls=[]
            def capture(*args,**settings):
                calls.append((args,settings))
                raise CapturedEnvironment('checked before Native reset')
            with patch('traffic_rl_env.TrafficLightEnv',side_effect=capture):
                validate=make_cql_traffic_validator(data,split,cfg)
                with self.assertRaises(CapturedEnvironment):validate(1,model)
                with self.assertRaises(CapturedEnvironment):evaluate_live_policy(model,data['meta'],cfg,{},(10001,))
                with self.assertRaises(CapturedEnvironment):train_live_ddqn(model,data,split,cfg,1.)
            self.assertEqual(len(calls),3)
            for paths,settings in calls:
                self.assertEqual(paths[:3],(cfg.live_map,cfg.live_nodes,cfg.live_signals))
                self.assertEqual(settings['meters_per_pixel'],.08)

    def test_map_scale_rejects_invalid_values(self):
        for value in (0,-1,.009,101,True,float('nan'),float('inf'),'0.08'):
            with self.subTest(scale=value),self.assertRaisesRegex(ValueError,'LIVE_METERS_PER_PIXEL|live_meters_per_pixel'):
                LiveEpisodeSampler(TrainConfig(live_meters_per_pixel=value))

    def test_greedy_rollouts_are_repeatable_without_weight_or_rng_changes(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);cfg=self.cfg(root);model=TrafficQNetwork(4,(16,),1,'free')
            meta=dict(min_green_s=1,group_order='free')
            settings=dict(duration=4,tg=5,tr=2,yellow=1,min_green=1,max_red=0,group_order='free',
                decision_interval=1,camera_range=73,short_limit=17,moderate_limit=49,groups='0,1,2,3',
                late_selection=False,reward_profile='sum_max_wait_v3',observation_schema='practical-v1')
            before=copy.deepcopy(model.state_dict());rng_before=torch.get_rng_state().clone();numpy_before=np.random.get_state()
            a=evaluate_live_policy(model,meta,cfg,settings,(10001,),0)
            b=evaluate_live_policy(model,meta,cfg,settings,(10001,),1)
            self.assertTrue(model.training);self.assertTrue(torch.equal(torch.get_rng_state(),rng_before))
            self.assertEqual(np.random.get_state()[0],numpy_before[0]);np.testing.assert_array_equal(np.random.get_state()[1],numpy_before[1])
            self.assertEqual(np.random.get_state()[2:],numpy_before[2:])
            for name,value in before.items():self.assertTrue(torch.equal(value,model.state_dict()[name]))
            for name in ('mean_reward_cost_per_s','mean_stopped_s','worst_max_stopped_s','total_arrivals','total_removals'):
                self.assertEqual(a[name],b[name])
            self.assertEqual(a['exploration'],0.);self.assertEqual(a['episodes'][0]['seed'],10001)
            self.assertEqual(a['engine'],'Native');self.assertEqual(a['episodes'][0]['engine'],'Native')
            self.assertAlmostEqual(a['episodes'][0]['simulation_seconds'],4)
            self.assertEqual(a['episodes'][0]['max_vehicles'],3)

    def test_periodic_validation_restores_selected_not_final_weights(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);dataset(root/'data','free')
            with contextlib.redirect_stdout(io.StringIO()):data=load_schema5_dataset(root/'data');split=split_dataset(data)
            cfg=self.cfg(root);model=TrafficQNetwork(4,(16,),1,'free');snapshots={}
            def score(model,meta,cfg,settings,seeds,step):
                snapshots[step]=copy.deepcopy(model.state_dict())
                return dict(step=step,exploration=0.,seeds=list(seeds),episodes=[dict(seed=10001,directory=str(root/'validation'))],
                    mean_reward_cost_per_s={0:3.,2:1.,3:2.}[step],mean_stopped_s=0.,
                    worst_max_stopped_s=0.,total_arrivals=0,total_removals=0)
            with patch('classification_notebook.evaluate_live_policy',side_effect=score),patch('classification_notebook.save_live_checkpoint',return_value={'weights':'verified.pt'}) as checkpoints,contextlib.redirect_stdout(io.StringIO()):
                history=train_live_ddqn(model,data,split,cfg,1.)
            self.assertEqual(checkpoints.call_count,3);self.assertEqual(len(history['checkpoints']),3)
            self.assertEqual([r['step'] for r in history['validation_rollouts']],[0,2,3])
            self.assertEqual(len(history['ddqn_loss']),3);self.assertEqual(history['exported_live_step'],2)
            self.assertEqual(history['exported_checkpoint_selection'],'greedy_simulator_validation')
            self.assertFalse(set(history['training_seeds'])&{10001})
            for name,value in snapshots[2].items():self.assertTrue(torch.equal(value,model.state_dict()[name]))
            self.assertTrue(any(not torch.equal(value,snapshots[3][name]) for name,value in snapshots[2].items()))
            records=[json.loads(s) for s in Path(history['validation_log']).read_text().splitlines()]
            self.assertEqual([r['is_best'] for r in records],[True,True,False])

    def test_notebook_has_one_visible_source_for_each_setting(self):
        cells=configuration_cells(dict(online_steps=17,online_max_vehicles=70,output_dir='my-output',live_meters_per_pixel=.08))
        self.assertEqual([c['id'] for c in cells if c['cell_type']=='code'],
            ['configuration-files','configuration-offline','configuration-live','configuration'])
        scope={}
        import classification_notebook as helpers
        scope.update(vars(helpers))
        with contextlib.redirect_stdout(io.StringIO()):
            for cell in cells:
                if cell['cell_type']=='code':exec(compile(''.join(cell['source']),cell['id'],'exec'),scope)
        self.assertEqual(scope['cfg'].online_steps,17);self.assertEqual(scope['cfg'].online_max_vehicles,70)
        self.assertEqual(scope['cfg'].output_dir,'my-output');self.assertFalse(scope['RUN_LIVE_TRAINING'])
        self.assertEqual(scope['cfg'].live_meters_per_pixel,.08)
        book=json.loads((ROOT/'training script/train 1232026.ipynb').read_text(encoding='utf-8'))
        self.assertNotIn('26e5ca8c',{c['id'] for c in book['cells']})
        sources={c['id']:''.join(c['source']) for c in book['cells']}
        self.assertIn('if RUN_LIVE_TRAINING:',sources['training'])
        self.assertNotIn('# ddqn_hist = train_live_ddqn',sources['training'])

    def test_live_replay_excludes_same_reward_version_with_a_different_scale(self):
        from LateDecisionTests import record
        with tempfile.TemporaryDirectory() as temporary,contextlib.redirect_stdout(io.StringIO()):
            root=Path(temporary);data=record(root/'data');split=split_dataset(data)
            cfg=self.cfg(root);cfg.online_steps=1;cfg.online_validation_interval=0
            cfg.online_reward_profile='dataset'
            cfg.live_map=str(ROOT/'tests/fixtures/native-camera-groups/map.png');cfg.live_nodes=str(ROOT/'tests/fixtures/native-camera-groups/network.nodes')
            cfg.live_signals=str(ROOT/'tests/fixtures/native-camera-groups/network.nodes.signals');cfg.live_groups='0,1,0,1,2,3,2,3'
            # The version/controller match, while historical data used another
            # physical wait scale. Such replay cannot share a Bellman objective.
            data['meta']['max_wait_scale_s']*=2
            model=TrafficQNetwork(4,(16,),data['meta']['min_green_s'],'free',data['meta']['camera_layout'],True,True,True)
            history=train_live_ddqn(model,data,split,cfg,1.)
            self.assertFalse(history['offline_replay_enabled'])
            self.assertFalse(history['validation_reward_matches_live'])
            self.assertNotEqual(history['dataset_reward']['reward_profile']['max_wait_scale_s'],
                                history['live_reward_profile']['max_wait_scale_s'])
            self.assertEqual(len(history['ddqn_loss']),1)


if __name__=='__main__':unittest.main()
