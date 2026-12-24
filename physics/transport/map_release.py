"""상태 파일을 원자적으로 교체하고, 이번 실행에 할당된 폴더만 사용한다."""
import os,json
from pathlib import Path
from tempfile import NamedTemporaryFile
ROOT=Path(__file__).resolve().parents[1]

def current_run():
    return Path(os.environ["TRANSPORT_RUN"]).resolve(strict=True)

def atomic(path,data):
    with NamedTemporaryFile('w', dir=path.parent, delete=False) as out:
        json.dump(data,out,ensure_ascii=False,separators=(',',':'))
    Path(out.name).replace(path)
