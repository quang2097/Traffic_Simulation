"""Stationary-junction defaults survive recording, training/export and deployment."""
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
sys.path.insert(0,str(ROOT/'scripts'));sys.path.insert(0,str(ROOT/'tests'))
from classification_notebook import TrainConfig,LiveEpisodeSampler,TrafficQNetwork,load_schema5_dataset,simulation_profile
from ClassificationNotebookTests import fixture
from export_notebook_weights import export_notebook_weights
from rl_policy_worker import Policy,merge_embedded_config
from traffic_rl_env import TrafficLightEnv

FIXTURE=ROOT/'tests/fixtures/signal-compliance'


class JunctionCleanupTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):torch.set_num_threads(1)

    def test_live_defaults_and_invalid_profile(self):
        cfg=TrainConfig();choice=LiveEpisodeSampler(cfg).next()
        self.assertEqual(choice['remove_stopped_open_junctions'],1)
        self.assertEqual(choice['open_junction_timeout_s'],3)
        for value in (0,float('nan'),True,3601):
            cfg.online_open_junction_timeout_s=value
            with self.assertRaises(ValueError):LiveEpisodeSampler(cfg)
        self.assertIsNone(simulation_profile({}))

    def test_runner_records_and_applies_profile_and_preserves_invalid_reset(self):
        with tempfile.TemporaryDirectory() as temporary:
            with TrafficLightEnv(FIXTURE/'custom-map3.png',FIXTURE/'seven-lane-routing4.nodes',FIXTURE/'seven-lane-routing4.nodes.signals',temporary,
                                 groups='0,1,2,3',duration=4,max_red=0) as env:
                _,info=env.reset(42)
                profile=dict(remove_stopped_open_junctions=True,open_junction_timeout_s=3)
                for k,v in profile.items():self.assertEqual(info['episode_settings'][k],v)
                self.assertEqual(info['removed_open_junction_vehicles'],0)
                directory=Path(info['directory'])
                for name in ('metadata.json','environment.json'):
                    meta=json.loads((directory/name).read_text());self.assertEqual(simulation_profile(meta),profile)
                before=copy.deepcopy(env.last)
                with self.assertRaisesRegex(RuntimeError,'timeout'):env._call('RESET 43 open_junction_timeout_s 0')
                self.assertEqual(before,env.last)
                _,info=env.reset(43,remove_stopped_open_junctions=False,open_junction_timeout_s=7)
                self.assertFalse(info['episode_settings']['remove_stopped_open_junctions'])
                self.assertEqual(info['episode_settings']['open_junction_timeout_s'],7)
                _,_,_,_,info=env.step(4)
                rows=[json.loads(line) for line in (Path(info['directory'])/'transitions.jsonl').read_text().splitlines()]
                self.assertTrue(rows)
                self.assertTrue(all('removed_open_junction_vehicles' in r and 'next_removed_open_junction_vehicles' in r for r in rows))

    def test_dataset_profile_export_and_ui_restore(self):
        for profile in (None,dict(remove_stopped_open_junctions=True,open_junction_timeout_s=3),dict(remove_stopped_open_junctions=False,open_junction_timeout_s=7)):
            with self.subTest(profile=profile),tempfile.TemporaryDirectory() as temporary:
                root=Path(temporary);fixture(root/'data')
                for path in (root/'data').glob('*/metadata.json'):
                    meta=json.loads(path.read_text())
                    if profile:meta.update(profile)
                    path.write_text(json.dumps(meta))
                data=load_schema5_dataset(root/'data')
                self.assertEqual(data['meta']['simulation'],profile)
                model=TrafficQNetwork(4,(16,),1.)
                # UI fixture uses Tg=5, Tr=2, min-green=1 and its own ROI.
                export_notebook_weights(model,data['meta'],root/'weights',np.asarray([data['rows'][0]['observation']],dtype=np.float32))
                for ext in ('pt','onnx'):
                    policy=Policy(root/f'weights/traffic_policy.{ext}')
                    expected=profile or dict(remove_stopped_open_junctions=True,open_junction_timeout_s=3)
                    self.assertEqual(policy.simulation_settings,expected)
                result=subprocess.run([str(ROOT/'build/sumo_ui_smoke.exe'),'policy-cleanup',sys.executable,str(root/'weights/traffic_policy.pt')],cwd=ROOT,timeout=60,capture_output=True,text=True)
                self.assertEqual(result.returncode,0,result.stdout+result.stderr)
                if profile:
                    config=json.loads((root/'weights/traffic_policy.pt.json').read_text())
                    wrong=copy.deepcopy(config);wrong['simulation']['open_junction_timeout_s']=10
                    with self.assertRaisesRegex(ValueError,'simulation'):merge_embedded_config(wrong,json.dumps(config))
                    path=next((root/'data').glob('*/metadata.json'));meta=json.loads(path.read_text());meta['open_junction_timeout_s']=4;path.write_text(json.dumps(meta))
                    with self.assertRaisesRegex(ValueError,'Mixed'):load_schema5_dataset(root/'data')


if __name__=='__main__':unittest.main()
