"""No-deadline recording -> both trainers -> exported policy -> actual UI control."""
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
from classification_notebook import load_schema5_dataset, validate_profile, TrainConfig, TrafficQNetwork, split_dataset, train_offline_cql
from export_notebook_weights import export_notebook_weights
from rl_policy_worker import Policy
from traffic_rl_env import TrafficLightEnv
from train_traffic_policy import load_dataset


class OptionalMaxRedTests(unittest.TestCase):
    def test_record_train_export_and_control_without_deadline(self):
        torch.set_num_threads(1)
        fixture=ROOT/'tests/fixtures/signal-compliance'
        with tempfile.TemporaryDirectory() as temporary:
            directory=Path(temporary);dataset=directory/'data'
            for seed in (70,71):
                with TrafficLightEnv(fixture/'custom-map3.png',fixture/'seven-lane-routing4.nodes',fixture/'seven-lane-routing4.nodes.signals',dataset,
                                     groups='0,1,2,3',observation_schema='practical-v1',duration=24,tg=5,tr=2,yellow=1,min_green=1,max_red=5,max_red_enabled=False,
                                     zero_probability=1,max_vehicles=10) as env:
                    obs,info=env.reset(seed)
                    self.assertFalse(info['max_red_enabled'])
                    finished=False
                    while not finished:
                        obs,_,terminated,truncated,info=env.step(4)
                        self.assertFalse(info['forced_switch'])
                        self.assertFalse(info['max_red_enabled'])
                        green=np.flatnonzero(obs[:,1]==2)
                        if len(green): self.assertEqual(green.tolist(),[0])
                        finished=terminated or truncated
                    self.assertGreater(obs[0,2],5)
            rows,metadata,_=load_dataset(dataset)
            self.assertEqual(metadata['controller']['max_red'],0)
            self.assertIs(metadata['controller']['max_red_enabled'],False)
            self.assertTrue(all(r['max_red_enabled'] is False and not r['forced_switch'] for r in rows))
            data=load_schema5_dataset(dataset)
            self.assertIs(data['meta']['max_red_enabled'],False)
            self.assertEqual(data['audit']['excluded_forced_rows'],0)
            cfg=TrainConfig(device='cpu',cql_epochs=2,cql_batch_size=4)
            model=TrafficQNetwork(4,(32,16),1)
            train_offline_cql(model,split_dataset(data),cfg)
            exported=directory/'notebook-weights'
            samples=np.asarray([r['observation'] for r in rows[:8]],dtype=np.float32)
            export_notebook_weights(model,data['meta'],exported,samples)
            for extension in ('pt','onnx'):
                policy=Policy(exported/('traffic_policy.'+extension))
                self.assertEqual(policy.timing['max_red'],0)
                self.assertIs(policy.timing['max_red_enabled'],False)
                self.assertEqual(policy.restore_mask,511)
            cli=directory/'cli-weights'
            result=subprocess.run([sys.executable,str(ROOT/'scripts/train_traffic_policy.py'),str(dataset),'--output',str(cli),
                                   '--updates','2','--batch-size','4','--no-sensor-noise'],capture_output=True,text=True,timeout=90)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            policy=Policy(cli/'traffic_policy.pt')
            self.assertEqual(policy.timing['max_red'],0)
            self.assertIs(policy.timing['max_red_enabled'],False)
            # Deterministic request fixture tests no-deadline metadata in the UI,
            # independent of traffic performance after just two training epochs.
            with torch.no_grad():
                for parameter in model.parameters(): parameter.zero_()
                model.adv_head.bias[-2]=10
            export_notebook_weights(model,data['meta'],exported,samples)
            result=subprocess.run([str(ROOT/'build/practical_policy_runtime_tests.exe'),sys.executable,str(ROOT/'scripts/rl_policy_worker.py'),
                                   str(exported/'traffic_policy.pt'),'4','5'],capture_output=True,text=True,timeout=45)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            result=subprocess.run([str(ROOT/'build/sumo_ui_smoke.exe'),'policy-notebook',sys.executable,str(exported/'traffic_policy.pt')],
                                  cwd=ROOT/'build',capture_output=True,text=True,timeout=60)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            # Same seed/camera/timers except for maximum-red mode must not mix.
            with TrafficLightEnv(fixture/'custom-map3.png',fixture/'seven-lane-routing4.nodes',fixture/'seven-lane-routing4.nodes.signals',dataset,
                                 groups='0,1,2,3',observation_schema='practical-v1',duration=8,tg=5,tr=2,yellow=1,min_green=1,max_red=5,zero_probability=1,max_vehicles=10) as env:
                env.reset(72)
                ended=False
                while not ended:
                    _,_,a,b,_=env.step(4);ended=a or b
            with self.assertRaisesRegex(ValueError,'Mixed controller'):
                load_dataset(dataset)
            with self.assertRaisesRegex(ValueError,'Mixed camera'):
                load_schema5_dataset(dataset)
            broken=copy.deepcopy(data['meta']);broken['max_red_enabled']=True
            with self.assertRaisesRegex(ValueError,'must agree'):
                validate_profile(broken)


if __name__=='__main__':
    unittest.main()
