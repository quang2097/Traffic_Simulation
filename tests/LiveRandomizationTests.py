"""Per-reset DDQN traffic randomization and the real Native runner protocol."""
import copy
import json
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
from pathlib import Path

import torch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'));sys.path.insert(0,str(ROOT/'tests'))
from classification_notebook import TrainConfig,LiveEpisodeSampler,TrafficQNetwork,load_schema5_dataset,split_dataset,train_live_ddqn
from traffic_rl_env import TrafficLightEnv
from GroupOrderTests import dataset

FIXTURE=ROOT/'tests/fixtures/signal-compliance'
MAP=FIXTURE/'custom-map3.png';NODES=FIXTURE/'seven-lane-routing4.nodes';SIGNALS=FIXTURE/'seven-lane-routing4.nodes.signals'


class LiveRandomizationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):torch.set_num_threads(1)

    def test_environment_rejects_other_engines_before_launch(self):
        with patch('traffic_rl_env.subprocess.Popen') as launch:
            with self.assertRaisesRegex(ValueError,'Native-only'):
                TrafficLightEnv(MAP,NODES,SIGNALS,engine='sumo')
            launch.assert_not_called()
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);(root/'environment.json').write_text('{"engine":"SUMO"}')
            env=TrafficLightEnv.__new__(TrafficLightEnv)
            env._call=lambda _:dict(directory=str(root))
            with self.assertRaisesRegex(RuntimeError,'Native'):
                env.reset(42)

    def test_sampler_reproducibility_and_fixed_modes(self):
        cfg=TrainConfig(online_min_vehicles=2,online_max_vehicles=7,online_seed=321)
        a=LiveEpisodeSampler(cfg,{73,74,75},{74});b=LiveEpisodeSampler(cfg,{73,74,75},{74})
        choices=[a.next() for _ in range(100)]
        self.assertEqual(choices,[b.next() for _ in range(100)])
        self.assertTrue(all(2<=c['max_vehicles']<=7 for c in choices))
        self.assertGreater(len({c['max_vehicles'] for c in choices}),1)
        self.assertEqual(len({c['seed'] for c in choices}),100)
        self.assertFalse({c['seed'] for c in choices}&{73,74,75,321})
        cfg.online_randomize_max_vehicles=False;cfg.online_randomize_seed=False
        fixed=LiveEpisodeSampler(cfg,{321},{74})
        for _ in range(3):self.assertEqual((fixed.next()['seed'],fixed.next()['max_vehicles']),(321,7))
        with self.assertRaisesRegex(ValueError,'validation/test'):LiveEpisodeSampler(cfg,(),{321})
        broken=copy.deepcopy(cfg);broken.online_min_rate=2;broken.online_max_rate=1
        with self.assertRaisesRegex(ValueError,'spawn rates'):LiveEpisodeSampler(broken)
        broken=copy.deepcopy(cfg);broken.online_min_vehicles=8
        with self.assertRaisesRegex(ValueError,'vehicle limits'):LiveEpisodeSampler(broken)

    def test_dynamic_reset_settings_and_invalid_reset_preserves_episode(self):
        with tempfile.TemporaryDirectory() as temporary:
            with TrafficLightEnv(MAP,NODES,SIGNALS,temporary,groups='0,1,2,3',max_red=0,tg=5,tr=2,yellow=1,min_green=1) as env:
                pid=env.process.pid
                _,info=env.reset(101,max_vehicles=2,duration=10,min_rate=.1,max_rate=.2,rate_change_min=1,rate_change_max=2,zero_probability=0)
                self.assertEqual((info['seed'],info['max_vehicles'],info['time']),(101,2,0))
                self.assertEqual(info['engine'],'Native')
                self.assertTrue(all(.1<=r['vehicles_per_s']<=.2 for r in info['spawn_rates']))
                _,_,_,_,info=env.step(4);before=copy.deepcopy(info)
                with self.assertRaisesRegex(RuntimeError,'demand'):env.reset(102,min_rate=2,max_rate=1)
                self.assertEqual(env.last,before)
                _,_,_,_,info=env.step(4);self.assertEqual(info['seed'],101);self.assertLessEqual(info['active_vehicles'],2)
                _,info=env.reset(102,max_vehicles=6,duration=5,min_rate=.4,max_rate=.8,rate_change_min=.5,rate_change_max=1,zero_probability=0)
                self.assertEqual(env.process.pid,pid)
                self.assertEqual((info['seed'],info['max_vehicles'],info['time'],info['active_vehicles']),(102,6,0,0))
                self.assertTrue(all(.4<=r['vehicles_per_s']<=.8 for r in info['spawn_rates']))

    def test_ddqn_episodes_record_actual_randomized_settings(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);dataset(root/'data','free');data=load_schema5_dataset(root/'data');splits=split_dataset(data)
            cfg=TrainConfig(device='cpu',online_steps=3,online_duration=4,online_batch_size=2,online_seed=321,online_progress_interval=2,
                online_min_vehicles=2,online_max_vehicles=7,online_min_rate=.3,online_max_rate=.8,
                online_rate_change_min=.5,online_rate_change_max=1.5,online_zero_probability=0,
                project_root=str(ROOT),output_dir=str(root/'model'),live_map=str(MAP),live_nodes=str(NODES),live_signals=str(SIGNALS),live_groups='0,1,2,3')
            model=TrafficQNetwork(4,(16,),1,'free');history=train_live_ddqn(model,data,splits,cfg,1)
            self.assertEqual(len(history['episodes']),3);self.assertEqual(len(history['ddqn_loss']),3)
            self.assertEqual(history['steps'],3);self.assertEqual(history['hold_only_steps'],3);self.assertEqual(history['choice_steps'],0)
            self.assertEqual(history['engine'],'Native');self.assertTrue(all(e['engine']=='Native' for e in history['episodes']))
            self.assertEqual(history['action_counts'],[0,0,0,0,3]);self.assertAlmostEqual(history['simulated_seconds'],12)
            progress=[json.loads(s) for s in Path(history['progress_log']).read_text().splitlines()]
            self.assertEqual(progress,history['progress']);self.assertEqual([p['steps'] for p in progress],[1,2,3])
            self.assertEqual(progress[-1]['completed_episodes'],3);self.assertIsNone(progress[-1]['voluntary_hold_fraction'])
            expected=LiveEpisodeSampler(cfg,{73,74,75},{r['seed'] for r in splits['validation']+splits['test']})
            for entry in history['episodes']:
                choice=expected.next();self.assertTrue(entry['completed'])
                for key,value in choice.items():self.assertEqual(entry[key],value)
                directory=Path(entry['directory']);meta=json.loads((directory/'metadata.json').read_text());env=json.loads((directory/'environment.json').read_text())
                self.assertEqual((meta['seed'],env['max_vehicles']),(choice['seed'],choice['max_vehicles']))
                self.assertEqual((meta['rate_min'],meta['rate_max']),(.3,.8))
                rows=[json.loads(line) for line in (directory/'transitions.jsonl').read_text().splitlines()]
                self.assertEqual(rows[0]['time'],0);self.assertTrue(rows[-1]['done']);self.assertAlmostEqual(rows[-1]['next_time'],4,places=6)
            recorded=load_schema5_dataset(root/'model/live-data');self.assertEqual(recorded['audit']['sessions'],3)
            events=[json.loads(s) for s in Path(history['episode_log']).read_text().splitlines()]
            self.assertEqual([r['event'] for r in events],['started','finished']*3)

    def test_cli_live_controls(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);dataset(root/'data','free')
            command=[sys.executable,str(ROOT/'scripts/train_traffic_policy.py'),str(root/'data'),'--output',str(root/'model'),
                '--updates','1','--batch-size','2','--online-steps','2','--online-duration','4','--online-seed','321',
                '--online-min-vehicles','2','--online-max-vehicles','7','--online-min-rate','.3','--online-max-rate','.8',
                '--online-rate-change-min','.5','--online-rate-change-max','1.5','--online-zero-probability','0',
                '--map',str(MAP),'--nodes',str(NODES),'--signals',str(SIGNALS),'--camera-groups','0,1,2,3']
            result=subprocess.run(command,capture_output=True,text=True,timeout=120)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            report=json.loads((root/'model/training_report.json').read_text());self.assertEqual(len(report['online_episodes']),2)
            self.assertEqual(len(report['online_training_seeds']),2)
            self.assertTrue(all(2<=r['max_vehicles']<=7 and r['min_rate']==.3 and r['max_rate']==.8 for r in report['online_episodes']))


if __name__=='__main__':unittest.main()
