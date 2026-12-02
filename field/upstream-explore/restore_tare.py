"""Restore the upstream source files changed by the old P9 release, before compiling."""
import hashlib
import sys
import tarfile
from pathlib import Path

COMMIT = 'b6760adb4280b379567c76f4e684ce628e28ef71'
ARCHIVE_SHA = 'bd843cf77ff317ae8246974f3a6c40b2213d54cc516f62af08c5f041c0826e18'


def restore(archive, workspace):
    with archive.open('rb') as stream:
        if hashlib.file_digest(stream, 'sha256').hexdigest() != ARCHIVE_SHA:
            raise ValueError('Unexpected TARE source archive')
    with tarfile.open(archive, 'r:gz') as upstream:
        for member in upstream:
            prefix = f'tare_planner-{COMMIT}/src/tare_planner/'
            if not member.isfile() or not member.name.startswith(prefix):
                continue
            name = member.name[len(prefix):]
            if name.split('/')[0] not in {'include', 'src', 'config', 'launch', 'rviz'}:
                continue
            path = workspace / 'src/tare_planner' / name
            content = upstream.extractfile(member).read()
            if name == 'src/sensor_coverage_planner/sensor_coverage_planner_ground.cpp':
                # Jazzy get_parameter needs a declaration for indoor.yaml's kUseFrontier.
                anchor = b'  this->declare_parameter<bool>("kAutoStart", false);'
                assert content.count(anchor) == 1
                content = content.replace(anchor, b'  this->declare_parameter<bool>("kUseFrontier", true);\n' + anchor)
            if content != path.read_bytes():
                path.write_bytes(content)


if __name__ == '__main__':
    restore(Path(sys.argv[1]), Path(sys.argv[2]))
