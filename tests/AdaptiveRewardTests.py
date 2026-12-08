"""Delay-focused rewards without changing classification inputs or clearance rules."""
import json
import sys
import tempfile
import unittest
from pathlib import Path
import numpy as np
import torch
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'));sys.path.insert(0,str(ROOT/'tests'))
from classification_notebook import TrainConfig,TrafficQNetwork,load_schema5_dataset,split_dataset,train_live_ddqn
from export_notebook_weights import export_notebook_weights,training_reward_profile
from rl_policy_worker import Policy
from traffic_rl_env import TrafficLightEnv
from ClassificationNotebookTests import fixture


class AdaptiveRewardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):torch.set_num_threads(1)

    def test_one_vehicle_costs_and_profile_round_trip(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary)
            with TrafficLightEnv(ROOT/'Map/hallo.png',ROOT/'Map/hallo.nodes',ROOT/'Map/hallo.nodes.signals',root/'data',
                    observation_schema='cameras-timed',duration=50,tr=2,yellow=1,tg=2,min_green=1,max_red=0,
                    max_vehicles=1,min_rate=2,max_rate=2,zero_probability=0,reward_profile='mean_max_wait_v2') as env:
                obs,info=env.reset(70)
                while not info['done']:obs,_,_,_,info=env.step(4)
                self.assertEqual(obs.size,36)
                self.assertGreater(info['mean_wait_penalty_total'],0)
                self.assertGreater(info['adaptive_max_wait_penalty_total'],0)
            data=load_schema5_dataset(root/'data');self.assertEqual(data['meta']['reward_version'],'mean_max_wait_v2')
            self.assertEqual(data['meta']['switch_penalty'],0)
            for row in data['all_rows']:
                costs=row['delay_reward_components'];self.assertAlmostEqual(row['reward'],-sum(costs.values()),places=5)
                self.assertEqual(costs['switch_penalty'],0)
            model=TrafficQNetwork(4,(16,),1,'free',data['meta']['camera_layout'],True,True)
            export_notebook_weights(model,data['meta'],root/'weights',np.asarray([r['observation'] for r in data['rows'][:4]],dtype=np.float32))
            for extension in ('pt','onnx'):
                policy=Policy(root/f'weights/traffic_policy.{extension}')
                self.assertEqual(policy.observation_size,36)
                self.assertEqual(policy.config['controller']['switch_penalty'],0)
                self.assertEqual(policy.config['reward_profile'],training_reward_profile(data['meta']))

    def test_old_rewards_are_not_mixed_into_live_replay(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);fixture(root/'data');data=load_schema5_dataset(root/'data')
            model=TrafficQNetwork(4,(16,),1)
            cfg=TrainConfig(online_reward_profile='mean_max_wait_v2',device='cpu',online_steps=2,online_duration=4,online_batch_size=2,project_root=str(ROOT),output_dir=str(root/'live'),
                live_map=str(ROOT/'Map/hallo.png'),live_nodes=str(ROOT/'Map/hallo.nodes'),live_signals=str(ROOT/'Map/hallo.nodes.signals'),
                live_groups='0,0,1,1,2,2,3,3')
            history=train_live_ddqn(model,data,split_dataset(data),cfg,1)
            self.assertFalse(history['offline_replay_enabled']);self.assertFalse(history['validation_reward_matches_live'])
            self.assertEqual(len(history['ddqn_loss']),2)
            self.assertEqual(data['meta']['reward_version'],'mean_max_wait_v2');self.assertEqual(data['meta']['switch_penalty'],0)
            repeated=train_live_ddqn(model,data,split_dataset(data),cfg,1)
            self.assertFalse(repeated['offline_replay_enabled'])
            self.assertEqual(repeated['dataset_reward']['reward_version'],'legacy')


if __name__=='__main__':unittest.main()
