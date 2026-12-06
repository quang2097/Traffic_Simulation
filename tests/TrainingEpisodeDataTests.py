"""Randomized UI episodes retain replay settings and trainer-safe boundaries."""
import json
import csv
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from classification_notebook import load_schema5_dataset,split_dataset
from train_traffic_policy import load_dataset


class TrainingEpisodeDataTests(unittest.TestCase):
    def test_randomized_episodes_load_in_both_trainers(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary)/'episodes'
            result=subprocess.run([str(ROOT/'build/sumo_ui_smoke.exe'),'training-episodes',str(root)],
                                  cwd=ROOT/'build',capture_output=True,text=True,timeout=60)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            rows=[json.loads(line) for line in (root/'transitions.jsonl').read_text().splitlines() if line]
            sessions={r['session_id'] for r in rows};self.assertEqual(len(sessions),5)
            random_seeds=[]
            for sid in sessions:
                meta=json.loads((root/sid/'metadata.json').read_text())
                environment=json.loads((root/sid/'environment.json').read_text())
                episode=[r for r in rows if r['session_id']==sid]
                self.assertEqual(episode[0]['time'],0)
                self.assertTrue(episode[-1]['done']);self.assertTrue(episode[-1]['truncated'])
                self.assertTrue(all(r['seed']==meta['seed'] and r['max_vehicles']==meta['max_vehicles'] and r['episode_index']==meta['episode_index'] for r in episode))
                self.assertEqual(environment['vehicle_limit'],meta['max_vehicles'])
                self.assertEqual(meta['speed_factor'],1.25)
                with (root/sid/'vehicle_profiles.csv').open() as stream:profiles=list(csv.DictReader(stream))
                self.assertAlmostEqual(float(profiles[2]['speed_mean']),6*1.25)
                self.assertAlmostEqual(float(profiles[2]['speed_sd']),1*1.25)
                self.assertTrue(3<=meta['max_vehicles']<=7)
                self.assertEqual(meta['episode_base_seed'],321)
                if meta['randomize_seed']:random_seeds.append(meta['seed'])
                else:self.assertEqual(meta['seed'],321)
            self.assertEqual(len(random_seeds),3);self.assertEqual(len(set(random_seeds)),3)
            data=load_schema5_dataset(root);self.assertGreaterEqual(data['audit']['sessions'],5)
            splits=split_dataset(data);self.assertTrue(splits['train'] and splits['validation'])
            cli_rows,metadata,_=load_dataset(root)
            self.assertEqual(len(cli_rows),len(rows));self.assertEqual(metadata['group_count'],data['meta']['group_count'])


if __name__=='__main__':unittest.main()
