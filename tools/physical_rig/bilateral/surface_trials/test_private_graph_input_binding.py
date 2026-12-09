import copy
import hashlib
from pathlib import Path
import tempfile
import unittest

from private_graph_input_binding import check


class PrivateGraphInputBindingTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)

        def file(name):
            path = self.root / name
            path.write_text(name)
            return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())

        world, environment, executable = file('WORLD.json'), file('env.json'), file('program')
        commands, parameters = [], []
        for name in ('broker', 'world', 'A', 'B', 'C', 'controller', 'legacy'):
            if name == 'world':
                args = [executable['path'], world['path'], world['sha256']]
            else:
                parameter = file(name + '.yaml')
                parameters.append(parameter)
                args = [executable['path'], '--ros-args', '--params-file', parameter['path']]
            commands.append(dict(name=name, executable=executable, args=args))
        self.graph = dict(hardware_admission=False, commands=commands, world=world,
                          environment=environment, source_refs=[], parameter_files=parameters)

    def test_exact_bound_arguments(self):
        self.assertTrue(check(self.graph)['world_arguments_checked'])

    def test_rebased_world_reference_with_stale_argv_digest(self):
        world = self.graph['world']
        path = Path(world['path'])
        path.write_text('new output directory')
        world['sha256'] = hashlib.sha256(path.read_bytes()).hexdigest()
        with self.assertRaisesRegex(ValueError, 'World argv'):
            check(self.graph)

    def test_world_wrong_path_or_extra_arguments(self):
        for args in (['unused', self.graph['world']['sha256']],
                     [self.graph['world']['path'], self.graph['world']['sha256'], 'extra']):
            graph = copy.deepcopy(self.graph)
            graph['commands'][1]['args'][1:] = args
            with self.assertRaisesRegex(ValueError, 'World argv'):
                check(graph)

    def test_parameter_path_and_duplicates(self):
        for mutation in ('wrong', 'duplicate', 'trailing'):
            graph = copy.deepcopy(self.graph)
            args = graph['commands'][0]['args']
            if mutation == 'wrong':
                args[-1] = graph['parameter_files'][1]['path']
            elif mutation == 'duplicate':
                args.extend(args[-2:])
            else:
                args.append('unbound')
            with self.assertRaises(ValueError):
                check(graph)

    def test_modified_file_and_wrong_executable(self):
        graph = copy.deepcopy(self.graph)
        graph['commands'][0]['args'][0] = '/unselected'
        with self.assertRaisesRegex(ValueError, 'executable'):
            check(graph)
        Path(self.graph['environment']['path']).write_text('changed')
        with self.assertRaisesRegex(ValueError, 'reference'):
            check(self.graph)


if __name__ == '__main__':
    unittest.main()
