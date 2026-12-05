import os

from uav_telemetry.log_writer import CsvLogWriter


def test_writes_rows_and_header(tmp_path):
    writer = CsvLogWriter(str(tmp_path / 'logs'), 'demo', ['a', 'b'])
    assert writer.write_row([1, 2]) is True
    writer.close()
    lines = open(writer.path, encoding='utf-8').read().splitlines()
    assert lines == ['a,b', '1,2']
    assert writer.written == 1 and writer.dropped == 0
    assert writer.take_warnings() == []


def test_fallback_folder_when_primary_fails(tmp_path):
    blocker = tmp_path / 'file.txt'
    blocker.write_text('x')  # обычный файл: внутри него папку не создать
    writer = CsvLogWriter(str(blocker / 'logs'), 'demo', ['a'], fallback_dir=str(tmp_path / 'spare'))
    assert writer.path is not None and os.path.dirname(writer.path) == str(tmp_path / 'spare')
    assert writer.write_row([1]) is True
    assert any('запасную' in text for text in writer.take_warnings())
    assert writer.take_warnings() == []  # предупреждения отдаются один раз


def test_no_folder_works_does_not_crash(tmp_path):
    blocker = tmp_path / 'file.txt'
    blocker.write_text('x')
    writer = CsvLogWriter(str(blocker / 'a'), 'demo', ['a'], fallback_dir=str(blocker / 'b'))
    assert writer.path is None
    assert writer.write_row([1]) is False and writer.write_row([2]) is False
    assert writer.dropped == 2
    assert any('не ведётся' in text for text in writer.take_warnings())


class BrokenFile:
    # Файл, у которого запись «ломается» (как при заполненном диске)
    def write(self, *_):
        raise OSError('No space left on device')

    def flush(self):
        pass

    def close(self):
        pass


def test_write_error_is_reported_once(tmp_path):
    writer = CsvLogWriter(str(tmp_path), 'demo', ['a'])
    import csv
    writer.file = BrokenFile()
    writer.writer = csv.writer(writer.file)
    assert writer.write_row([1]) is False
    assert 'No space left' in writer.take_error()
    assert writer.take_error() is None
    assert writer.write_row([2]) is False  # файл закрыт: строки считаются потерянными
    assert writer.dropped == 2
