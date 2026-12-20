"""Mini7 Logger. The analysis and recovery paths never open HID."""
from __future__ import annotations

import argparse
import json
import subprocess
from pathlib import Path
import sys

from analyze import read
from osu_io import record, export, metadata_path, file_digest, firmware_version, PAIRED_RELEASES, LOGGER_VERSION
from osu_report import html, summary
from osu_stats import analyze, GUIDE

ROOT = Path(__file__).resolve().parents[2]


def last_csv(directory):
    p = max(directory.glob('pen_*.csv'), key=lambda p:p.stat().st_mtime_ns, default=None)
    if p is None:
        raise ValueError(f'Нет файлов pen_*.csv в {directory}')
    return p


def write_report(directory, stem, result, page):
    """Do not overwrite a CSV, an existing report or a user's edited file."""
    directory.mkdir(exist_ok=True, parents=True)
    data = json.dumps(result, indent=2, allow_nan=False, ensure_ascii=False)+'\n'
    for i in range(1000):
        name = stem + (f'_{i:03d}' if i else '')
        j, h = directory/(name+'.osu.json'), directory/(name+'.osu.html')
        if j.exists() or h.exists():
            if j.is_file() and h.is_file() and j.read_text(encoding='utf-8') == data and h.read_text(encoding='utf-8') == page:
                return h, j
            continue
        try:
            with j.open('x', encoding='utf-8', newline='\n') as f:
                f.write(data)
            with h.open('x', encoding='utf-8', newline='\n') as f:
                f.write(page)
            return h, j
        except FileExistsError:
            continue
    raise FileExistsError('Не нашлось свободного имени для отчёта')


def process(src, out=None, mode=None, version=None, console_only=False, compare=False):
    if src.suffix.lower() != '.csv':
        raise ValueError('Ожидается CSV или .m7raw')
    initial = src.stat()
    digest = file_digest(src)
    meta = {}
    if metadata_path(src).exists():
        meta = json.loads(metadata_path(src).read_text(encoding='utf-8'))
        if not isinstance(meta,dict) or meta.get('sha256') != digest:
            raise ValueError('CSV изменился или метаданные от другой записи. Версия не подтверждена.')
        if mode and mode != meta.get('mode') or version and version != meta.get('version'):
            raise ValueError('Режим или версия не совпадает с метаданными CSV.')
        mode, version = meta.get('mode'), meta.get('version')
        if (mode not in ('normal','paired') or type(version) is not int
                or not isinstance(meta.get('firmware'),str)):
            raise ValueError('Неверные поля версии или режима.')
        if firmware_version(meta['firmware']) != version:
            raise ValueError('Версия в метаданных не совпадает с дескриптором USB.')
        if mode=='paired' and meta['firmware'] not in PAIRED_RELEASES:
            raise ValueError('Формат парных данных этой сборки не подтверждён.')
        if type(meta.get('guided',False)) is not bool or (meta.get('guided') and mode!='paired'):
            raise ValueError('Сценарий диагностики не совпадает с режимом в метаданных.')
    mode = mode or 'normal'
    if mode == 'paired' and version not in (35,36,37):
        raise ValueError('Для старого парного CSV нужны --mode paired и --version 35, 36 или 37.')
    if compare and mode != 'paired':
        raise ValueError('Сравнение требует парного CSV. В обычной записи нет входа фильтра.')
    m, leaves, counts = read(src)
    final = src.stat()
    if (initial.st_size,initial.st_mtime_ns) != (final.st_size,final.st_mtime_ns):
        raise ValueError('Файл ещё записывается. Дождись сохранения CSV.')
    if meta and meta.get('count') != sum(counts.values()):
        raise ValueError('Число строк CSV не совпадает с метаданными.')
    result = analyze(m, leaves, counts, mode=mode, version=version,
                     guided=bool(meta.get('guided',False)), offset_s=float(meta.get('first_offset_s',0)))
    result.update(file=src.name, sha256=digest, logger=LOGGER_VERSION,
                  origin='metadata' if meta else 'manual' if version else 'unknown')
    if meta:
        result.update(firmware=meta['firmware'], immediate=int(meta.get('immediate',0)),
                      stop=meta.get('stop'), buffers=meta.get('buffers'))
        if meta.get('stop') in ('recovered','interrupted'):
            result['warnings'].append('Запись завершилась досрочно или восстановлена из промежуточного файла.')
        if meta.get('incomplete_bytes'):
            result['warnings'].append('Неполный последний пакет исключён при восстановлении.')
        if meta.get('guided') and meta.get('stop')!='timer':
            result['warnings'].append('Сценарий 90 секунд завершён не полностью.')
    if (compare or meta.get('mode')=='paired') and 'pairs' in result:
        from osu_compare import compare as compare_filters
        try:
            result['compare'] = compare_filters(m,version)
            ab = result['compare']
            if 'first_check' in ab:
                first = ab['first_check']
                result['warnings'].append(
                    f'После {first["warmup"]} отсчётов совпало {first["exact"]}/{first["n"]}, '
                    f'максимальная ошибка {first["worst"]} ед. Для всех отрезков прогрев '
                    f'увеличен до {ab["warmup"]} отсчётов. Сравнение охватывает {ab["n"]} точек.')
        except (ValueError, OSError, subprocess.SubprocessError) as exc:
            result['warnings'].append(f'Сравнение пропущено. {exc}')
    print('CSV',src)
    for line in summary(result):
        print(line)
    if not console_only:
        h, j = write_report(out or src.parent, src.stem, result, html(result,m))
        print('HTML',h)
        print('JSON',j)
    return result


def menu():
    print('\nMini7 Logger   ·   osu! / OpenTabletDriver\n'
          '  1   Игра до нажатия Enter. Только чтение, без команд планшету.\n'
          '  2   Диагностика v36/v37 на 90 секунд. Временная передача данных до фильтра.\n'
          '  3   Разобрать последний CSV. Планшет не нужен.\n'
          '  4   Игра с диагностикой до Enter или до 5 минут. Сравнение v36 и v37.\n'
          '  0   Выйти\n')
    action = input('Выбери 1, 2, 3, 4 или 0  > ').strip()
    if action == '2':
        print('\nПодсказки появятся в консоли. Диагностика не меняет прошивку или настройки OTD.')
        for start,end,cue in GUIDE:
            print(f'  {start:02}–{end:02} с   {cue}')
        if input('Enter, когда будешь готов. Для отмены введи 0  > ').strip():
            return '0'
    if action == '4':
        print('\nДиагностика v36/v37 временно передаёт координаты до фильтра. Данные останутся в pen_logs.')
        if input('Enter, чтобы начать игру с записью. Для отмены введи 0  > ').strip():
            return '0'
    return action


def main(argv=None):
    p = argparse.ArgumentParser(description='XP-Pen Deco mini7 · локальная запись и анализ osu!')
    cmd = p.add_mutually_exclusive_group()
    cmd.add_argument('--analyze',type=Path,metavar='CSV',help='анализ CSV или восстановление .m7raw без HID')
    cmd.add_argument('--latest',action='store_true',help='последний CSV без HID')
    cmd.add_argument('--record',action='store_true',help='начать запись игры до Enter или на заданное время')
    cmd.add_argument('--guided',action='store_true',help='парный тест v36/v37 на 90 секунд с подсказками')
    p.add_argument('--mode',choices=('normal','paired'),help='для записи или старого CSV без .meta.json')
    p.add_argument('--version',type=int,choices=(34,35,36,37),help='только для старого CSV без метаданных')
    p.add_argument('--seconds',type=int,help='длительность записи, парный режим 1–330 с')
    p.add_argument('--root',type=Path,default=ROOT,help='папка xppen_work')
    p.add_argument('--out-dir',type=Path,help='каталог для новых файлов')
    p.add_argument('--tag',default='',help='дополнительная метка файла')
    p.add_argument('--quiet',action='store_true',help='скрыть текущие счётчики')
    p.add_argument('--console-only',action='store_true',help='анализ без сохранения HTML и JSON')
    p.add_argument('--compare',action='store_true',help='сравнить v36 и v37 через rustc. Для парных CSV с метаданными включено автоматически')
    a = p.parse_args(argv)
    logs = a.root/'pen_logs'
    if not (a.analyze or a.latest or a.record or a.guided):
        if a.seconds is not None or a.tag or a.mode or a.version or a.compare:
            p.error('Выбери --record, --guided, --analyze или --latest.')
        if not sys.stdin.isatty():
            p.error('Нужен интерактивный терминал или явная команда.')
        chosen = menu()
        if chosen == '1':
            a.record = True
        elif chosen == '2':
            a.guided = True
        elif chosen == '3':
            a.latest = True
        elif chosen == '4':
            a.record, a.mode, a.seconds = True, 'paired', 300
            a.compare, a.tag = True, 'game'
        else:
            return 0
    if a.analyze or a.latest:
        if a.seconds is not None or a.tag:
            p.error('При разборе файла не задавай длительность или метку записи.')
        src = a.analyze or last_csv(logs)
        if src.suffix.lower()=='.m7raw':
            if a.console_only:
                p.error('Для восстановления нужно сохранить CSV.')
            src = export(src)
        result = process(src, a.out_dir, a.mode, a.version, a.console_only, a.compare)
        return 2 if a.compare and 'compare' not in result else 0
    if a.version is not None:
        p.error('При записи версия считывается с устройства.')
    if a.guided and (a.mode=='normal' or a.seconds not in (None,90)):
        p.error('Сценарий требует режима paired и длительности 90 с.')
    mode = 'paired' if a.guided else a.mode or 'normal'
    if a.compare and mode!='paired':
        p.error('Для сравнения нужна парная запись.')
    seconds = (90 if mode=='paired' else 0) if a.seconds is None else a.seconds
    if seconds < 0 or mode=='paired' and not 1<=seconds<=330:
        p.error('Проверь длительность. Парная запись допускает 1–330 секунд.')
    if not seconds and not sys.stdin.isatty():
        p.error('Вне интерактивной консоли укажи --seconds.')
    src, ok = record(a.root, a.out_dir or logs, mode, seconds, a.tag, a.guided, a.quiet)
    result = process(src, console_only=a.console_only, compare=a.compare)
    if mode=='paired' and 'pairs' not in result:
        return 2
    if a.compare and 'compare' not in result:
        return 2
    return 0 if ok else 1


def run():
    for s in (sys.stdout, sys.stderr):
        if hasattr(s,'reconfigure'):
            s.reconfigure(encoding='utf-8',errors='replace')
    try:
        return main()
    except (ValueError,OSError,RuntimeError,EOFError,StopIteration,ImportError) as exc:
        print(f'Ошибка. {exc or "Проверь содержимое CSV."}',file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print('\nОстановлено.',file=sys.stderr)
        return 130


if __name__ == '__main__':
    raise SystemExit(run())
