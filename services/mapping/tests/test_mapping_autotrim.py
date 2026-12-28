import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


class MappingAutotrimTest(unittest.TestCase):
    def test_source_is_gated_on_the_rtabmap_process(self):
        source = (ROOT / "scripts" / "mapping_autotrim.c").read_text()
        self.assertIn("__attribute__((constructor))", source)
        self.assertIn("malloc_trim(0)", source)
        self.assertIn("/proc/self/comm", source)
        self.assertIn("AUTOTRIM_ONLY", source)
        self.assertIn("pthread_create", source)

    def test_build_script_produces_the_preload_library(self):
        source = (ROOT / "scripts" / "build_mapping_autotrim.sh").read_text()
        self.assertIn("mapping_autotrim.c", source)
        self.assertIn("-shared", source)
        self.assertIn("libmapping_autotrim.so", source)
        self.assertIn("gcc", source)

    def test_package_build_compiles_it_for_docker_and_native(self):
        source = (ROOT / "scripts" / "build.sh").read_text()
        self.assertEqual(source.count("build_mapping_autotrim.sh"), 2)
        self.assertIn('docker run --rm --entrypoint bash', source)
        self.assertIn('bash "$PKG/scripts/build_mapping_autotrim.sh"', source)

    def test_start_engine_preloads_it_only_for_component_container(self):
        source = (ROOT / "scripts" / "start_engine.sh").read_text()
        self.assertIn('AUTOTRIM_LIB="${MAPPING_AUTOTRIM_LIB:-', source)
        self.assertIn('export LD_PRELOAD=', source)
        self.assertIn("export AUTOTRIM_ONLY=component_conta", source)
        self.assertIn('MAPPING_AUTOTRIM:-true', source)

    def test_built_library_is_not_committed(self):
        ignored = (ROOT / ".gitignore").read_text()
        self.assertIn("scripts/libmapping_autotrim.so", ignored)


if __name__ == "__main__":
    unittest.main()
