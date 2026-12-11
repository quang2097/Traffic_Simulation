"""Recovery policies keep the live contract and do not modify in-memory weights."""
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
from classification_notebook import (TrainConfig,TrafficQNetwork,save_live_recovery,train_live_ddqn,
    load_schema5_dataset,split_dataset)
from traffic_rl_env import TrafficLightEnv
from rl_policy_worker import Policy
import LiveValidationTests as fixtures
from GroupOrderTests import dataset


class LiveCheckpointTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):torch.set_num_threads(1)

    def test_recovery_exports_current_weights_with_native_late_contract(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);cfg=fixtures.LiveValidationTests().cfg(root)
            with TrafficLightEnv(cfg.live_map,cfg.live_nodes,cfg.live_signals,root/'native',groups=cfg.live_groups,
                duration=4,tg=5,tr=2,yellow=1,min_green=1,max_red=0,late_selection=True,
                observation_schema='cameras-timed',reward_profile='sum_max_wait_v3',camera_range=73,short_limit=17,moderate_limit=49) as env:
                obs,info=env.reset(123);obs,_,_,_,info=env.step(4)
            model=TrafficQNetwork(4,(16,),1,'free',info['camera_layout'],True,True,True)
            before=copy.deepcopy(model.state_dict());rng=torch.get_rng_state().clone()
            Path(cfg.output_dir).mkdir()
            (Path(cfg.output_dir)/'live_episode_settings.jsonl').write_text(json.dumps(dict(event='started',directory=info['directory']))+'\n')
            with contextlib.redirect_stdout(io.StringIO()):result=save_live_recovery(model,cfg,root/'recovered')
            self.assertTrue(torch.equal(torch.get_rng_state(),rng))
            for name,value in before.items():self.assertTrue(torch.equal(value,model.state_dict()[name]))
            policy=Policy(result['weights'])
            self.assertTrue(policy.late_selection);self.assertEqual(policy.config['controller_mode'],'late_green_v1')
            self.assertEqual(policy.config['controller']['camera_range'],73)
            self.assertEqual(policy.config['camera_layout'],info['camera_layout'])
            sample=np.asarray(obs,dtype=np.float32).reshape(1,-1)
            with torch.inference_mode():
                torch.testing.assert_close(policy.model(torch.from_numpy(sample)),model(torch.from_numpy(sample)))

    def test_step_failure_exports_recovery_and_does_not_retry_action(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);dataset(root/'data','free');cfg=fixtures.LiveValidationTests().cfg(root)
            cfg.online_validation_interval=0
            with contextlib.redirect_stdout(io.StringIO()):data=load_schema5_dataset(root/'data');split=split_dataset(data)
            model=TrafficQNetwork(4,(16,),1,'free');before=copy.deepcopy(model.state_dict())
            with patch('traffic_rl_env.TrafficLightEnv.step',side_effect=RuntimeError('recording I/O error')) as step,patch('classification_notebook.save_live_recovery',return_value={'weights':'recovered.pt'}) as recovery,contextlib.redirect_stdout(io.StringIO()):
                with self.assertRaisesRegex(RuntimeError,'recovered.pt'):
                    train_live_ddqn(model,data,split,cfg,1.)
            self.assertEqual(step.call_count,1);recovery.assert_called_once_with(model,cfg)
            for name,value in before.items():self.assertTrue(torch.equal(value,model.state_dict()[name]))


if __name__=='__main__':unittest.main()
