"""RViz가 읽을 수 있는 미터 단위 STL 부품만 안전하게 복원한다."""
import json
from pathlib import Path
import re
import struct
from zipfile import ZipFile

ARCHIVE = Path(__file__).resolve().with_name("workcell_parts.zip")


def unpack(destination=None):
    with ZipFile(ARCHIVE) as archive:
        parts = json.loads(archive.read("parts.json"))
        names = set()
        for part in parts:
            name = part["file"]
            if not re.fullmatch(r"[a-z0-9_]+\.stl", name) or name in names:
                raise ValueError("부품 파일명 오류")
            names.add(name)
            content = archive.read(name)
            if (len(content) != 84 + 50 * part["faces"] or
                    struct.unpack_from("<I", content, 80)[0] != part["faces"]):
                raise ValueError("삼각형 개수 불일치 · " + name)
            if destination is not None:
                (destination / name).write_bytes(content)
        if {p["frame"] for p in parts} != set(range(-1, 57)):
            raise ValueError("작업대 또는 로봇의 강체가 누락됐습니다.")
        return parts


if __name__ == "__main__":
    parts = unpack()
    print("RViz 형상 검사 완료 · 부품", len(parts), "개 · 삼각형", sum(p["faces"] for p in parts), "개")
