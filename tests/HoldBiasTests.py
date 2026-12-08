"""Distinguish required holds and voluntary choices without altering traffic rules."""
import copy
import json
import sys
import unittest
from pathlib import Path
import numpy as np
import torch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from classification_notebook import (TrainConfig,TrafficQNetwork,decision_coverage,sampling_pools,
    sample_training_indices,validation_metrics,live_epsilon,select_live_action)


def row(choice,action=4,reward=0):
    obs=np.zeros((4,5),dtype=np.float32);obs[:,3:]=-1;obs[0,1:3]=[2,10]
    if choice:obs[1,0]=2
    return dict(observation=obs.reshape(-1).tolist(),next_observation=obs.reshape(-1).tolist(),
                action=action,reward=reward,duration_s=1,terminated=True,
                action_mask=[0,int(choice),0,0,1],next_action_mask=[0,int(choice),0,0,1])


class HoldBiasTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):torch.set_num_threads(1)

    def test_live_exploration_of_legal_alternatives_to_hold(self):
        cfg=TrainConfig(device='cpu',online_steps=60000)
        self.assertEqual(live_epsilon(cfg,0),.5)
        self.assertAlmostEqual(live_epsilon(cfg,48000),.05)
        self.assertAlmostEqual(live_epsilon(cfg,59999),.05)
        for name,value in (('online_epsilon_start',1.1),('online_epsilon_end',.6),('online_epsilon_end',False),('online_epsilon_decay_fraction',0),('online_progress_interval',0)):
            broken=copy.deepcopy(cfg);setattr(broken,name,value)
            with self.assertRaises(ValueError):live_epsilon(broken,0)
        model=TrafficQNetwork(4,(8,),1)
        with torch.no_grad():
            for p in model.parameters():p.zero_()
            model.adv_head.bias[-1]=10
        sample=row(True);obs=np.asarray(sample['observation'],dtype=np.float32);mask=np.asarray(sample['action_mask'],dtype=bool)
        rng=np.random.default_rng(42)
        self.assertEqual(select_live_action(model,obs,mask,cfg,rng,0),(4,False))
        choices=[select_live_action(model,obs,mask,cfg,rng,1) for _ in range(200)]
        self.assertEqual({action for action,_ in choices},{1,4})
        self.assertTrue(all(explored for _,explored in choices))
        locked=np.asarray(row(False)['action_mask'],dtype=bool)
        self.assertEqual(select_live_action(model,obs,locked,cfg,rng,1),(4,False))

    def test_reproducible_sampling_keeps_real_transitions(self):
        rows=[row(False) for _ in range(950)]+[row(True,1) for _ in range(50)]
        original=copy.deepcopy(rows);cfg=TrainConfig(device='cpu',cql_sampling='decision_balanced');pools=sampling_pools(rows)
        indices=sample_training_indices(rows,cfg,np.random.default_rng(42),pools=pools)
        np.testing.assert_array_equal(indices,sample_training_indices(rows,cfg,np.random.default_rng(42),pools=pools))
        self.assertEqual(sum(any(rows[i]['action_mask'][:-1]) for i in indices),750)
        self.assertEqual(len(indices),len(rows));self.assertEqual(rows,original)
        cfg.cql_sampling='uniform'
        np.testing.assert_array_equal(sample_training_indices(rows,cfg,np.random.default_rng(42)),np.random.default_rng(42).permutation(len(rows)))
        for only in (rows[:10],rows[-10:]):
            cfg.cql_sampling='decision_balanced'
            self.assertEqual(set(sample_training_indices(only,cfg,np.random.default_rng(42))),set(range(10)))
        cfg.cql_decision_fraction=1
        with self.assertRaisesRegex(ValueError,'strictly between'):sample_training_indices(rows,cfg,np.random.default_rng(42))

    def test_hold_diagnostics_and_validation_pool_weighting(self):
        rows=[row(False) for _ in range(8)]+[row(True,1,reward=-10),row(True,4,reward=-10)]
        coverage=decision_coverage(rows,5)
        self.assertEqual(coverage['hold_only_rows'],8);self.assertEqual(coverage['choice_rows'],2)
        self.assertEqual(coverage['logged_choice_action_counts'],[0,1,0,0,1])
        model=TrafficQNetwork(4,(8,),1)
        with torch.no_grad():
            for p in model.parameters():p.zero_()
            model.adv_head.bias[-1]=1
        before=copy.deepcopy(model.state_dict());cfg=TrainConfig(device='cpu',cql_sampling='decision_balanced')
        metrics=validation_metrics(model,rows,cfg,1)
        self.assertEqual(metrics['action_counts'],[0,0,0,0,10])
        self.assertEqual(metrics['choice_action_counts'],[0,0,0,0,2])
        self.assertEqual(metrics['choice_hold_fraction'],1.)
        self.assertEqual(metrics['legal_action_counts'],[0,2,0,0,10])
        self.assertAlmostEqual(metrics['selection_td_loss'],.75*metrics['choice_td_loss']+.25*metrics['hold_only_td_loss'])
        cfg.cql_sampling='uniform';uniform=validation_metrics(model,rows,cfg,1)
        self.assertEqual(uniform['selection_td_loss'],uniform['td_loss'])
        for name,value in model.state_dict().items():torch.testing.assert_close(value,before[name])
        self.assertIsNone(validation_metrics(model,rows[:8],cfg,1)['choice_hold_fraction'])
        json.dumps(metrics,allow_nan=False)

    def test_notebook_forms_and_diagnostics(self):
        for name in ('train 1232026.ipynb','train 1232026 colab.ipynb'):
            nb=json.loads((ROOT/'training script'/name).read_text(encoding='utf-8'))
            cells={c.get('id'):''.join(c['source']) for c in nb['cells']}
            self.assertIn('CQL_SAMPLING = "uniform"',cells['configuration'])
            self.assertIn('cql_decision_fraction=CQL_DECISION_FRACTION',cells['configuration'])
            self.assertIn('plot_training_diagnostics(',cells['diagnostics'])
            self.assertIn('choice_action_counts',cells['helpers'])


if __name__=='__main__':unittest.main()
