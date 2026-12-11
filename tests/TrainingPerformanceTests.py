"""Actual traffic metrics, legacy reports, per-epoch validation and graph export."""
import contextlib
import copy
import csv
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import torch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'));sys.path.insert(0,str(ROOT/'tests'))
from training_performance import episode_metric_rows,save_training_performance
from classification_notebook import TrafficQNetwork,make_cql_traffic_validator,train_offline_cql,load_schema5_dataset,split_dataset
import LiveValidationTests as validation_fixture
from GroupOrderTests import dataset


class TrainingPerformanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):torch.set_num_threads(1)

    def test_old_history_keeps_unknowns_and_marks_partial_episode(self):
        live=dict(episodes=[dict(index=1,seed=123,steps=5,simulated_seconds=10,completed=True,
            return_sum=-20,mean_stopped_s=3,max_stopped_s=8,arrivals=2,max_vehicles=10),
            dict(index=2,seed=124,steps=2,simulated_seconds=4,completed=False,return_sum=-12,arrivals=1)])
        rows=episode_metric_rows(live)
        self.assertEqual(rows[0]['reward_cost_per_s'],2);self.assertEqual(rows[0]['throughput_per_hour'],720)
        self.assertIsNone(rows[0]['voluntary_hold_fraction']);self.assertIsNone(rows[0]['camera_stopped_vehicle_seconds'])
        self.assertEqual(rows[1]['training_step_start'],5);self.assertFalse(rows[1]['completed'])
        with tempfile.TemporaryDirectory() as temporary:
            result=save_training_performance(live,output_dir=temporary)
            self.assertEqual(result['partial_episodes'],1)
            for name in result['figures']:
                self.assertTrue((Path(temporary)/name).read_bytes().startswith(b'\x89PNG\r\n\x1a\n'))
            with (Path(temporary)/'live_episode_metrics.csv').open(newline='') as stream:table=list(csv.DictReader(stream))
            self.assertEqual(table[0]['camera_stopped_vehicle_seconds'],'')

    def test_validation_graphs_use_actual_seed_metrics(self):
        record=dict(step=100,mean_stopped_s=3,worst_max_stopped_s=9,total_arrivals=4,total_removals=0,mean_reward_cost_per_s=2,
            episodes=[dict(seed=10,simulation_seconds=10,mean_stopped_s=2,max_stopped_s=8,arrivals=1,
                           camera_stopped_vehicle_seconds=10,choice_steps=3,voluntary_holds=1),
                      dict(seed=11,simulation_seconds=10,mean_stopped_s=4,max_stopped_s=9,arrivals=3,
                           camera_stopped_vehicle_seconds=30,choice_steps=1,voluntary_holds=1)])
        with tempfile.TemporaryDirectory() as temporary:
            result=save_training_performance(dict(validation_rollouts=[record]),dict(traffic_validation=[dict(record,epoch=1)]),temporary)
            self.assertIn('cql_epoch_performance.png',result['figures']);self.assertIn('greedy_validation_performance.png',result['figures'])
            with (Path(temporary)/'live_ddqn_validation_metrics.csv').open(newline='') as stream:row=next(csv.DictReader(stream))
            self.assertEqual(float(row['camera_stopped_vehicle_seconds']),20)
            self.assertEqual(float(row['throughput_per_hour']),720)
            self.assertEqual(float(row['voluntary_hold_fraction']),.5)

    def test_cql_selects_measured_traffic_checkpoint(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);dataset(root/'data','free')
            with contextlib.redirect_stdout(io.StringIO()):data=load_schema5_dataset(root/'data');split=split_dataset(data)
            cfg=validation_fixture.LiveValidationTests().cfg(root);cfg.cql_epochs=3;cfg.cql_batch_size=2;cfg.patience=0
            model=TrafficQNetwork(4,(16,),1,'free');snapshots={}
            def validate(epoch,model):
                snapshots[epoch]=copy.deepcopy(model.state_dict())
                return dict(epoch=epoch,step=epoch,mean_reward_cost_per_s={1:3.,2:1.,3:2.}[epoch])
            with patch('classification_notebook.save_training_performance'),contextlib.redirect_stdout(io.StringIO()):
                history,_,best=train_offline_cql(model,split,cfg,validate)
            self.assertEqual(best,2);self.assertEqual(len(history['traffic_validation']),3)
            self.assertEqual(history['checkpoint_selection'],'greedy_simulator_validation')
            for name,value in snapshots[2].items():self.assertTrue(torch.equal(value,model.state_dict()[name]))

    def test_native_epoch_rollouts_preserve_model_and_controller(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);dataset(root/'data','free')
            with contextlib.redirect_stdout(io.StringIO()):data=load_schema5_dataset(root/'data');split=split_dataset(data)
            cfg=validation_fixture.LiveValidationTests().cfg(root);cfg.cql_validation_interval=1;cfg.cql_epochs=2;cfg.cql_batch_size=2
            model=TrafficQNetwork(4,(16,),1,'free');before=copy.deepcopy(model.state_dict());rng=torch.get_rng_state().clone()
            validate=make_cql_traffic_validator(data,split,cfg)
            with contextlib.redirect_stdout(io.StringIO()):result=validate(1,model)
            self.assertEqual(result['epoch'],1);self.assertEqual(result['engine'],'Native')
            self.assertTrue(torch.equal(torch.get_rng_state(),rng))
            for name,value in before.items():self.assertTrue(torch.equal(value,model.state_dict()[name]))
            meta=json.loads((Path(result['episodes'][0]['directory'])/'metadata.json').read_text())
            self.assertEqual(meta.get('controller_mode','committed_v1'),'committed_v1')
            self.assertEqual(meta['switch_penalty'],data['meta']['switch_penalty'])
            with contextlib.redirect_stdout(io.StringIO()):history,_,best=train_offline_cql(model,split,cfg,validate)
            self.assertEqual(len(history['traffic_validation']),2)
            self.assertTrue((root/'model/cql_epoch_performance.png').exists())
            self.assertIn(best,(1,2))


if __name__=='__main__':unittest.main()
