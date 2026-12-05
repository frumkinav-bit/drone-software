"""Запись журнала в CSV-файл с обработкой ошибок диска. Здесь нет ROS, поэтому всё проверяется обычными тестами.

Что делает CsvLogWriter, если что-то идёт не так:
  - основная папка не создаётся или не открывается -> пробует запасную папку и запоминает предупреждение;
  - нет ни одной рабочей папки -> не падает, а считает потерянные строки (dropped);
  - ошибка записи посреди работы (диск заполнен, файл пропал) -> запоминает текст ошибки, закрывает файл
    и дальше только считает потерянные строки.
Узел забирает тексты предупреждений и ошибок методами take_warnings() и take_error() и пишет их в свой журнал.
"""
import csv
import os
from datetime import datetime, timezone


class CsvLogWriter:
    def __init__(self, directory, prefix, columns, fallback_dir=None, now=None):
        self.columns = columns
        self.file = None            # открытый файл или None, если писать некуда
        self.writer = None
        self.path = None            # путь к файлу журнала (None, если не открыт)
        self.written = 0            # сколько строк записано
        self.dropped = 0            # сколько строк потеряно из-за ошибок
        self._warnings = []         # предупреждения для узла (папка заменена на запасную и т. п.)
        self._error = None          # последняя ошибка записи, которую узел ещё не показал

        # Имя файла содержит время запуска, чтобы разные запуски не перезаписывали друг друга
        moment = now or datetime.now(timezone.utc)
        name = moment.strftime(f'{prefix}_%Y%m%d_%H%M%S.csv')

        candidates = [directory] + ([fallback_dir] if fallback_dir else [])
        for index, folder in enumerate(candidates):
            try:
                os.makedirs(folder, exist_ok=True)           # создаём папку, если её нет
                path = os.path.join(folder, name)
                self.file = open(path, 'w', newline='', encoding='utf-8')
                self.writer = csv.writer(self.file)
                self.writer.writerow(columns)                # первая строка — заголовки
                self.file.flush()                            # сразу сбрасываем на диск
                self.path = path
                if index > 0:
                    self._warnings.append(f'Папка «{directory}» недоступна, журнал пишется в запасную папку «{folder}»')
                break
            except (OSError, ValueError) as error:
                self._warnings.append(f'Не удалось открыть журнал в папке «{folder}»: {error}')
                self._close_quietly()
        if self.file is None:
            self._warnings.append('Журнал не ведётся: нет ни одной доступной папки')

    def write_row(self, row):
        """Записывает строку. Возвращает True, если записано; при ошибке не бросает исключение."""
        if self.file is None:
            self.dropped += 1
            return False
        try:
            self.writer.writerow(row)
            self.file.flush()  # сбрасываем на диск: при аварийной остановке данные не потеряются
            self.written += 1
            return True
        except (OSError, ValueError) as error:
            # Диск заполнен, файл закрыт или удалён: запоминаем ошибку и больше в этот файл не пишем
            self._error = f'Ошибка записи в журнал {self.path}: {error}. Дальше строки не записываются'
            self.dropped += 1
            self._close_quietly()
            return False

    def take_warnings(self):
        """Возвращает накопленные предупреждения (один раз) и очищает список."""
        warnings, self._warnings = self._warnings, []
        return warnings

    def take_error(self):
        """Возвращает текст новой ошибки записи (один раз) или None."""
        error, self._error = self._error, None
        return error

    def close(self):
        self._close_quietly()

    def _close_quietly(self):
        if self.file is not None:
            try:
                self.file.close()
            except (OSError, ValueError):
                pass  # закрываем «по возможности»: ошибка закрытия уже ничего не меняет
        self.file = None
        self.writer = None
