"""Run the Colab notebook's Python workflow with Drive/download calls stubbed."""
import contextlib
import hashlib
import io
import json
import os
import re
import sys
import tempfile
import types
import unittest
import zipfile
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from create_colab_notebook import main as generate_colab
from ClassificationNotebookTests import fixture
from rl_policy_worker import Policy


class ColabNotebookTests(unittest.TestCase):
    def test_generation_preserves_original_and_excludes_local_runtimes(self):
        original = ROOT/'training script/train 1232026.ipynb'
        before = hashlib.sha256(original.read_bytes()).digest()
        with contextlib.redirect_stdout(io.StringIO()):
            generate_colab()
        self.assertEqual(hashlib.sha256(original.read_bytes()).digest(),before)
        notebook = json.loads((ROOT/'training script/train 1232026 colab.ipynb').read_text(encoding='utf-8'))
        source = '\n'.join(''.join(cell['source']) for cell in notebook['cells'])
        self.assertIsNone(re.search(r'C\+\+|Windows|\.exe\b|PROJECT_ROOT|train_live|traffic_rl_env|\.signals',source,re.I))
        self.assertEqual(notebook['metadata']['colab']['name'],'train 1232026 colab.ipynb')
        for cell in notebook['cells']:
            if cell['cell_type']=='code':
                self.assertEqual(cell['outputs'],[])
                compile(''.join(cell['source']),cell['id'],'exec')

    def test_colab_cells_train_export_and_download(self):
        notebook_path = ROOT/'training script/train 1232026 colab.ipynb'
        notebook = json.loads(notebook_path.read_text(encoding='utf-8'))
        with tempfile.TemporaryDirectory() as temporary:
            directory=Path(temporary);dataset=directory/'data';fixture(dataset)
            fake_colab=types.ModuleType('google.colab')
            fake_colab.drive=types.SimpleNamespace(mount=Mock())
            fake_colab.files=types.SimpleNamespace(download=Mock())
            scope={'__name__':'__main__'}
            environment={'MPLBACKEND':'Agg','MPLCONFIGDIR':str(directory/'matplotlib')}
            with patch.dict(sys.modules,{'google.colab':fake_colab}), patch.dict(os.environ,environment), contextlib.redirect_stdout(io.StringIO()):
                for cell in notebook['cells']:
                    if cell['cell_type']!='code': continue
                    exec(compile(''.join(cell['source']),str(notebook_path)+':'+cell['id'],'exec'),scope)
                    if cell['id']=='configuration':
                        cfg=scope['cfg'];cfg.root_dir=str(dataset);cfg.output_dir=str(directory/'output')
                        cfg.cql_epochs=2;cfg.cql_batch_size=2;cfg.device='cpu'
                        scope['device']=torch.device('cpu')
                        torch.set_num_threads(1)
            fake_colab.drive.mount.assert_called_once_with('/content/drive')
            fake_colab.files.download.assert_called_once_with(str(directory/'output/traffic_policy_bundle.zip'))
            self.assertFalse(hasattr(scope['cfg'],'online_steps'))
            self.assertNotIn('train_live_ddqn',scope)
            output=directory/'output'
            report=json.loads((output/'training_report.json').read_text(encoding='utf-8'))
            self.assertEqual(report['training_mode'],'offline_cql')
            self.assertNotIn('live',report)
            self.assertEqual(report['dataset']['excluded_forced_rows'],3)
            self.assertTrue(report['validation'] and report['test'])
            with zipfile.ZipFile(output/'traffic_policy_bundle.zip') as archive:
                self.assertEqual(set(archive.namelist()),{'traffic_policy.pt','traffic_policy.onnx','traffic_policy.pt.json',
                                                        'traffic_policy.onnx.json','model_meta.json','training_report.json'})
            # Load each weight on its own, preserving portability and embedded ROI.
            standalone=directory/'standalone';standalone.mkdir()
            state=np.asarray(scope['splits']['test'][0]['observation'],dtype=np.float32)
            mask=np.asarray([0,0,0,1,1],dtype=bool)
            with torch.no_grad():
                scores=scope['q_net'](torch.from_numpy(state.reshape(1,-1))).numpy()[0]
            action=int(np.where(mask,scores,-np.inf).argmax())
            for extension in ('pt','onnx'):
                weight=standalone/('colab_export.'+extension)
                weight.write_bytes((output/('traffic_policy.'+extension)).read_bytes())
                policy=Policy(weight)
                self.assertEqual((policy.algorithm,policy.groups,policy.features,policy.restore_mask),('DuelingDQN',4,5,511))
                self.assertEqual((policy.timing['camera_range'],policy.timing['short_limit'],policy.timing['moderate_limit']),(73,17,49))
                self.assertEqual(policy.predict(state.tolist(),mask.astype(int).tolist()),[int(action==g) for g in range(4)])


if __name__=='__main__':
    unittest.main()
