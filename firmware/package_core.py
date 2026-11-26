"""Build the root Core.zip for importing the current firmware into an MDK project."""
from pathlib import Path, PurePosixPath
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo


FIRMWARE = Path(__file__).resolve().parent


def package(output):
    files = {p.relative_to(FIRMWARE).as_posix(): p for p in (FIRMWARE / 'Core/Inc').glob('*.h')}
    project = ET.parse(FIRMWARE / 'sources.uvprojx')
    for element in project.findall('.//File/FilePath'):
        path = PurePosixPath(element.text.replace('\\', '/'))
        if path.match('Core/Src/*.c'):
            name = 'Core/Src/' + path.name
            files[name] = FIRMWARE / name
    # The in-tree MDK/GNU entry includes ../../../main.c. A drop-in Core tree
    # must carry the actual application even when the repository is absent.
    if 'Core/Src/main.c' not in files:
        raise ValueError('MDK project has no Core/Src/main.c')
    files['Core/Src/main.c'] = FIRMWARE.parent / 'main.c'

    with TemporaryDirectory(dir=output.parent) as tmp:
        archive = Path(tmp) / 'Core.zip'
        with ZipFile(archive, 'w') as bundle:
            for name, source in sorted(files.items()):
                info = ZipInfo(name)  # Fixed ZIP epoch; omit checkout timestamps.
                info.create_system = 3
                info.external_attr = 0o100644 << 16
                bundle.writestr(info, source.read_bytes(), compress_type=ZIP_DEFLATED, compresslevel=9)
        archive.replace(output)


if __name__ == '__main__':
    package(FIRMWARE.parent / 'Core.zip')
