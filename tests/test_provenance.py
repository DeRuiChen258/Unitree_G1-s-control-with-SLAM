import hashlib
import json
from pathlib import Path
import tempfile
import unittest
import zipfile
from simulation.provenance import capture


class ProvenanceTests(unittest.TestCase):
    def test_launch_archive_preserves_exact_source_even_after_workspace_changes(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);(root/'src').mkdir();source=root/'src/core.cpp';source.write_bytes(b'int stable = 1;\n')
            (root/'scripts').mkdir();(root/'scripts/env.sh').write_bytes(b'export EXAMPLE=1\n')
            (root/'cmake').mkdir();(root/'cmake/Compiler.cmake').write_bytes(b'set(CMAKE_CXX_STANDARD 17)\n')
            (root/'build').mkdir();(root/'build/CMakeCache.txt').write_bytes(b'CMAKE_BUILD_TYPE:STRING=Release\n')
            launch=root/'launch.json';digest=capture(root,launch);report=json.loads(launch.read_text())
            archive=root/report['source_and_binary_archive'];before=archive.read_bytes()
            self.assertEqual(hashlib.sha256(before).hexdigest(),report['archive_sha256'])
            source.write_bytes(b'int changed = 2;\n')
            with zipfile.ZipFile(archive) as z:
                self.assertEqual(z.read('src/core.cpp'),b'int stable = 1;\n')
                self.assertEqual(z.read('scripts/env.sh'),b'export EXAMPLE=1\n')
                self.assertEqual(z.read('cmake/Compiler.cmake'),b'set(CMAKE_CXX_STANDARD 17)\n')
                self.assertEqual(z.read('build/CMakeCache.txt'),b'CMAKE_BUILD_TYPE:STRING=Release\n')
                for name,sha in report['source_and_binary_sha256'].items():
                    self.assertEqual(hashlib.sha256(z.read(name)).hexdigest(),sha)
            second=root/'second.json';self.assertNotEqual(capture(root,second),digest)
            self.assertEqual(archive.read_bytes(),before)


if __name__=='__main__':unittest.main()
