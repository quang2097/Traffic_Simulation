"""Speed recipes, episode scaling and the real training runner."""
import copy
import csv
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'));sys.path.insert(0,str(ROOT/'tests'))
from classification_notebook import TrainConfig,LiveEpisodeSampler
from traffic_rl_env import TrafficLightEnv
from LiveRandomizationTests import MAP,NODES,SIGNALS
from GroupOrderTests import dataset


class SpeedSamplingTests(unittest.TestCase):
    def test_sampler_types_scaling_and_validation(self):
        cfg=TrainConfig(online_speed_means='3,4,5,6,7',online_speed_stds='0,.2,.3,.4,.5',
                        online_randomize_speed=True,online_speed_factor_min=.8,online_speed_factor_max=1.2)
        a,b=LiveEpisodeSampler(cfg),LiveEpisodeSampler(cfg)
        choices=[a.next() for _ in range(20)];self.assertEqual(choices,[b.next() for _ in range(20)])
        self.assertTrue(all(.8<=c['speed_factor']<=1.2 for c in choices))
        self.assertGreater(len({c['speed_factor'] for c in choices}),1)
        self.assertTrue(all(c['speed_mean_2']==5 and c['speed_std_0']==0 for c in choices))
        broken=copy.deepcopy(cfg);broken.online_speed_means='3,4'
        with self.assertRaisesRegex(ValueError,'five'):LiveEpisodeSampler(broken)
        broken=copy.deepcopy(cfg);broken.online_speed_means='50,4,5,6,7'
        with self.assertRaisesRegex(ValueError,'Effective speed'):LiveEpisodeSampler(broken)
        broken=copy.deepcopy(cfg);broken.online_speed_stds='0,0,-1,0,0'
        with self.assertRaisesRegex(ValueError,'Effective speed'):LiveEpisodeSampler(broken)
        broken=copy.deepcopy(cfg);broken.online_road_speed_limit=51
        with self.assertRaisesRegex(ValueError,'Road speed'):LiveEpisodeSampler(broken)

    def test_actual_sampled_speeds_and_saved_profiles(self):
        with tempfile.TemporaryDirectory() as temporary:
            settings={f'speed_mean_{i}':20. for i in range(5)}
            settings.update({f'speed_std_{i}':0. for i in range(5)})
            with TrafficLightEnv(MAP,NODES,SIGNALS,temporary,groups='0,1,2,3',max_red=0,tr=2,yellow=1,min_green=1) as env:
                _,info=env.reset(101,max_vehicles=10,duration=12,min_rate=3,max_rate=3,zero_probability=0,
                                 speed_factor=.5,road_speed_limit=12,**settings)
                self.assertTrue(all(p['mean_m_s']==10 and p['std_m_s']==0 for p in info['vehicle_speed_profiles']))
                _,_,_,_,info=env.step(4)
                self.assertGreater(info['active_vehicles'],0)
                self.assertEqual((info['desired_speed_min'],info['desired_speed_max']),(10,10))
                first=Path(info['directory'])
                before=copy.deepcopy(info)
                with self.assertRaises(RuntimeError):env.reset(102,speed_mean_0=-1)
                self.assertEqual(env.last,before)
                _,info=env.reset(102,speed_factor=1.2,road_speed_limit=15)
                self.assertTrue(all(p['mean_m_s']==24 for p in info['vehicle_speed_profiles']))
                _,_,_,_,info=env.step(4)
                self.assertEqual((info['desired_speed_min'],info['desired_speed_max']),(24,24))
                second=Path(info['directory'])
            for folder,mean,factor in ((first,10,.5),(second,24,1.2)):
                with (folder/'vehicle_profiles.csv').open() as stream:profiles=list(csv.DictReader(stream))
                self.assertTrue(all(float(p['speed_mean'])==mean and float(p['speed_sd'])==0 for p in profiles))
                self.assertEqual(json.loads((folder/'environment.json').read_text())['speed_factor'],factor)

    def test_cli_speed_options(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);dataset(root/'data','free')
            args=[sys.executable,str(ROOT/'scripts/train_traffic_policy.py'),str(root/'data'),'--output',str(root/'model'),
                  '--updates','1','--batch-size','2','--online-steps','1','--online-duration','4','--map',str(MAP),'--nodes',str(NODES),
                  '--signals',str(SIGNALS),'--camera-groups','0,1,2,3','--online-speed-means','3,4,5,6,7','--online-speed-stds','0,0,0,0,0',
                  '--online-randomize-speed','--online-speed-factor-min','1.1','--online-speed-factor-max','1.1','--online-road-speed-limit','10']
            result=subprocess.run(args,capture_output=True,text=True,timeout=120)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            report=json.loads((root/'model/training_report.json').read_text());entry=report['online_episodes'][0]
            self.assertEqual(entry['speed_factor'],1.1)
            self.assertAlmostEqual(entry['vehicle_speed_profiles'][2]['mean_m_s'],5.5)


if __name__=='__main__':unittest.main()
