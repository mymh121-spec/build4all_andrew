"""긴 물리 시험을 포함한 전체 테스트를 여러 작업에 균등하게 나눈다."""
from pathlib import Path
import sys
import unittest


def cases(suite):
    for test in suite:
        if isinstance(test, unittest.TestSuite):
            yield from cases(test)
        else:
            yield test


if __name__ == "__main__":
    index, count = map(int, sys.argv[1:])
    discovered = unittest.defaultTestLoader.discover(str(Path(__file__).resolve().parent))
    selected = list(cases(discovered))[index::count]
    if not selected:
        raise RuntimeError("시험 그룹이 비었습니다.")
    result = unittest.TextTestRunner(verbosity=2).run(unittest.TestSuite(selected))
    sys.exit(not result.wasSuccessful())
