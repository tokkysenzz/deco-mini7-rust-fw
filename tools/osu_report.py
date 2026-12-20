"""Local summary and standalone HTML for the mini7 logger. No active content."""
from html import escape
from pathlib import Path
import numpy as np


def fmt(x, digits=0):
    if x < 0 and round(x, digits) == 0:
        x = 0
    return f'{x:,.{digits}f}'.replace(',', '\u202f').replace('.', ',')


def half_time(row, i):
    return fmt(row['median'][i]) if row['median'][i] is not None else f'>{row["limit"]}'


def simple_table(headers, rows, wrap=False):
    th = ''.join(f'<th>{escape(str(s))}</th>' for s in headers)
    body = []
    for row in rows:
        cells = []
        for n, value in enumerate(row):
            style = ' class="wrap"' if wrap and n == 0 else ''
            cells.append(f'<td{style}>{escape(str(value))}</td>')
        body.append('<tr>'+''.join(cells)+'</tr>')
    return '<div class="table"><table><thead><tr>'+th+'</tr></thead><tbody>'+''.join(body)+'</tbody></table></div>'


def card(caption, value, note, style=''):
    return (f'<div class="card {style}"><span>{escape(caption)}</span>'
            f'<b>{escape(value)}</b><small>{escape(note)}</small></div>')


def state_name(g):
    return {'recovered': 'Ритм восстановился', 'shift': 'Остался сдвиг',
            'unknown': 'Мало данных'}[g['state']]


def gap_text(g):
    return '—' if g['residual'] is None else fmt(g['residual'], 1)


def gap_figure(m, gap):
    """Show arrival phase relative to the 1 ms grid. Do not plot across a LEAVE."""
    j = int(np.searchsorted(m[:, 0], gap['seq']))
    if j >= len(m) or j < 5:
        return ''
    end = min(j+30, len(m))
    rows = m[j-5:end]
    last = np.flatnonzero((rows[:, 6] != m[j, 6]) | (rows[:, 0] != np.arange(j-5, end)-j+gap['seq']))
    if len(last):
        rows = rows[:last[0]]
    if len(rows) < 8:
        return ''
    rel = np.arange(len(rows))-5
    diff = rows[:, 1]/1000.-rel
    diff -= np.median(diff[:5])
    lo = min(0., float(diff.min()))
    hi = max(1., float(diff.max()))
    X = lambda n: 46+372*(n+5)/(len(diff)-1)
    Y = lambda t: 155-124*(t-lo)/(hi-lo)
    plot = ['<figure><svg viewBox="0 0 442 200" role="img" aria-label="Сдвиг времени относительно сетки в одну миллисекунду">']
    for y in (hi, (hi+lo)/2, lo):
        plot.append(f'<line class="tick" x1="46" y1="{Y(y):.2f}" x2="418" y2="{Y(y):.2f}"/>'
                    f'<text x="40" y="{Y(y)+4:.2f}" text-anchor="end">{fmt(y, 1)}</text>')
    plot.append(f'<line class="zero" x1="46" y1="{Y(0)}" x2="418" y2="{Y(0)}"/>')
    for n in (0, 5, 10, 15, 20, 25):
        if n <= rel[-1]:
            plot.append(f'<text x="{X(n):.2f}" y="176" text-anchor="middle">{n}</text>')
    pts = ' '.join(f'{X(n):.2f},{Y(t):.2f}' for n, t in zip(rel, diff))
    plot.append(f'<polyline class="series" points="{pts}"/><circle cx="{X(0):.2f}" cy="{Y(diff[5]):.2f}" r="4" fill="#d6652e"/>'
                '<text x="46" y="15">мс</text><text x="418" y="196" text-anchor="end">пакеты после паузы</text></svg>')
    plot.append(f'<figcaption>Сдвиг времени приёма возле пакета № {gap["seq"]}. Ноль по горизонтали соответствует первому пакету после паузы.</figcaption></figure>')
    return ''.join(plot)


def path_figure(m, motion):
    j = int(np.searchsorted(m[:, 0], motion['peak_seq']))
    start, stop = max(0, j-10), min(len(m), j+10)
    around = m[start:stop]
    around = around[around[:, 6] == m[j, 6]]
    if len(around) < 2:
        return ''
    peak = int(np.searchsorted(around[:, 0], m[j, 0]))
    v = around[:, 2:4]
    scale = min(378/max(1.,np.ptp(v[:, 0])), 152/max(1.,np.ptp(v[:, 1])))
    points = (v-(v.min(0)+v.max(0))/2)*scale+[221, 100]
    coords = ' '.join(f'{x:.2f},{y:.2f}' for x, y in points)
    a, b = points[peak-1:peak+1]
    dots = ''.join(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="2.6" fill="var(--accent)"/>' for x, y in points)
    return ('<figure><svg viewBox="0 0 442 200" role="img" aria-label="Траектория вокруг самого длинного шага">'
            f'<polyline class="series" points="{coords}"/>{dots}<line class="peak" x1="{a[0]}" y1="{a[1]}" x2="{b[0]}" y2="{b[1]}"/>'
            f'</svg><figcaption>Координаты планшета. Оранжевым выделен шаг к пакету №&nbsp;{motion["peak_seq"]}.</figcaption></figure>')


def summary(r):
    c = r['counts']
    ver = r.get('firmware') or (f'v{r["version"]} (задана вручную)' if r['version'] else 'версия неизвестна')
    lines = [f'{ver}   {r["mode"]}   PEN {c.get("PEN",0)}   LEAVE {c.get("LEAVE",0)}   KEYS {c.get("KEYS",0)}']
    for warning in r['warnings']:
        lines.append('Внимание. '+warning)
    t = r.get('timing')
    if not t:
        return lines
    med, p95, p99, p999, peak = [v/1000 for v in t['us']]
    lines.append(f'{t["hz"]:.5f} Гц   {t["n"]} интервалов   {t["active_s"]:.3f} с')
    lines.append(f'Интервалы, мс   p50 {med:.4f}   p95 {p95:.4f}   p99 {p99:.4f}   p99.9 {p999:.4f}   max {peak:.4f}')
    gaps = t['gaps']
    n = sum(g['state']=='recovered' for g in gaps)
    lines.append(f'Пауз >2.35 мс   {len(gaps)}   из них >15 мс   {t["over15"]}   вернулись в ритм ±0.3 мс   {n}')
    for g in sorted(gaps, key=lambda a: -a['width'])[:5]:
        lines.append(f'  {g["t"]:.4f} с   {g["width"]/1000:.4f} мс   Δ через 30 пакетов {gap_text(g)} мкс   {state_name(g)}')
    mo = r['motion']
    lines.append(f'Шаг max {mo["step"][-1]:.1f} ед. в {mo["peak_t"]:.3f} с   сонаправлены {mo["support"]}/{mo["neighbors"]} соседних шагов   резких возвратов {mo["reversals"]}')
    if mo['longest']:
        z = mo['longest']
        lines.append(f'Самый длинный участок без изменения XY   {z["ms"]:.2f} мс с {z["t"]:.3f} с')
    if 'pairs' in r:
        tr = r['pairs']
        lines.append(f'Парных измерений для разбора {tr["usable"]}   отсечек {tr["clipped"]}   полных повторов {tr["repeats"]}')
        fixed = r['fixed_output']
        if fixed['runs']:
            z = fixed['top'][0]
            lines.append(f'Постоянные XY от 60 измерений   серий {fixed["runs"]}   наибольший сдвиг среднего входа {z["drift"]:.2f} ед. в серии с {z["start"]:.3f} с')
    for key, name in [('quiet', 'Мало движения'), ('hold', 'Удержание по сценарию')]:
        if key in r:
            w = r[key]
            lines.append(f'{name}   {w["n"]} окон × 200   без изменений {w["constant"]}   σXY p50/p90 {w["radial"][0]:.3f}/{w["radial"][1]:.3f} ед.')
            if key+'_raw' in r:
                v = r[key+'_raw']
                lines.append(f'  До фильтра σXY p50/p90 {v["radial"][0]:.3f}/{v["radial"][1]:.3f} ед.')
    if 'pairs' not in r:
        lines.append('Видны выходные XY. Неподвижность руки и удержание фильтром здесь неразличимы.')
    if 'compare' in r:
        ab = r['compare']
        lines.append(f'Сравнение на одном входе   v36 → v37   прогрев {ab["warmup"]}   для v{r["version"]} совпало с записью {ab["exact"]}/{ab["n"]}, максимальная ошибка {ab["worst"]} ед.')
        if ab.get('windows'):
            lines.append(f'  Спокойных окон {ab["windows"]}   медиана σXY {ab["radial"][0]:.3f} → {ab["radial"][1]:.3f} ед.')
        for row in ab['speed']:
            lines.append(f'  {row["low"]}–{row["high"]} ед./отсчёт   оценка отставания {row["lag"][0]:.3f} → {row["lag"][1]:.3f} отсчёта')
        for z in ab.get('corrections', []):
            lines.append(f'  Модель сдвига на {z["size"]} ед.   половина за {half_time(z,0)} → {half_time(z,1)} отсчётов   без отклика за {z["limit"]} отсчётов {z["misses"][0]} → {z["misses"][1]} из {z["trials"]}')
    lines.append('Время измерено на ПК. Пауза чтения сама по себе не доказывает потерю пакетов.')
    return lines

def html(r, m):
    style = Path(__file__).with_name('osu_style.css').read_text(encoding='utf-8')
    version = r.get('firmware') or (f'v{r["version"]} · вручную' if r.get('version') else 'Версия не записана')
    label = 'Парная диагностика' if r['mode']=='paired' else 'Движение пера'
    c = r['counts']
    name = escape(r['file'])
    out = ['<!doctype html><html lang="ru"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">',
           '<meta http-equiv="Content-Security-Policy" content="default-src \'none\'; style-src \'unsafe-inline\'">',
           f'<title>{label} · {name}</title><style>{style}</style></head><body><main>',
           f'<header><div><span class="logo">DECO MINI7</span><span class="pill">{escape(version)}</span></div>',
           f'<h1>{label} в osu!</h1><p class="sub">{name} · {fmt(c.get("PEN",0))} отчётов пера · '
           f'выходов из зоны {c.get("LEAVE",0)} · событий клавиш {c.get("KEYS",0)}</p></header>']
    for w in r['warnings']:
        out.append(f'<section class="warn">{escape(w)}</section>')
    t = r.get('timing')
    if not t:
        return ''.join(out)+'</main></body></html>'
    mo = r['motion']
    gaps = t['gaps']
    rec = sum(g['state']=='recovered' for g in gaps)
    shifted = sum(g['state']=='shift' for g in gaps)
    out += ['<div class="cards">',
            card('Частота, Гц', fmt(t['hz'], 3), f'{fmt(t["active_s"], 3)} с в зоне'),
            card('Интервал p95, мс', fmt(t['us'][1]/1000, 3), f'p99,9  ·  {fmt(t["us"][3]/1000, 3)} мс'),
            card('Максимум, мс', fmt(t['us'][4]/1000, 3), f'Дольше 15 мс  ·  {t["over15"]}'),
            card('Ритм восстановился', f'{rec} из {len(gaps)}' if gaps else 'Без пауз', 'Для пауз дольше 2,35 мс',
                 'warn' if shifted else ''),
            '</div><div class="two"><section><h2>Паузы на стороне чтения</h2>']
    if gaps:
        longest = max(gaps, key=lambda a:a['width'])
        out.append(f'<p>Самый длинный интервал возник на {fmt(longest["t"], 4)} с. {state_name(longest)}.</p>')
        out.append(gap_figure(m, longest))
    else:
        out.append('<p>Все интервалы внутри активных участков уложились в 2,35 мс.</p>')
    out.append('<p class="note">Время фиксирует Windows. Короткая серия быстрых чтений после паузы может вернуть поток на прежнюю сетку 1 мс.</p></section>')
    out.append(f'<section><h2>Самый длинный шаг</h2><p>{fmt(mo["step"][-1],1)} ед. за {fmt(mo["peak_dt"]/1000,3)} мс на {fmt(mo["peak_t"],3)} с.</p>')
    out.append(path_figure(m, mo))
    out.append(f'<p class="note">В пределах 60° от направления шага лежат {mo["support"]} из {mo["neighbors"]} соседних ненулевых шагов. За всю запись найдено резких возвратов за один пакет — {mo["reversals"]}.</p></section></div>')
    out.append('<section><h2>Интервалы между отчётами пера</h2>')
    out.append(f'<p>{fmt(t["n"])} интервалов между соседними PEN в одной зоне. Все длинные паузы учтены. В диапазоне 0,60–1,35 мс находятся {fmt(t["nominal"])} интервалов, короче этого диапазона {fmt(t["early"])}, длиннее {fmt(t["late"])}.</p>')
    if gaps:
        ordered = sorted(gaps, key=lambda x:-x['width'])[:50]
        out.append(simple_table(['Пакет', 'Время, с', 'Пауза, мс', 'Остаток, мкс', 'Через 30 пакетов'],
                                [(g['seq'], fmt(g['t'], 4), fmt(g['width']/1000,4), gap_text(g),state_name(g)) for g in ordered]))
        if len(gaps)>50:
            out.append('<p>Показаны 50 самых длинных пауз. Полная выборка доступна в JSON.</p>')
    out.append('<p class="note">Сравниваем медианный сдвиг относительно 1 кГц за пять пакетов до паузы и пять в конце следующих 30. Допуск ±300 мкс. Прочерк означает, что сравнение невозможно. Число потерянных измерений по этим меткам определить нельзя.</p></section>')
    out.append('<section><h2>Удержание и мелкие движения</h2>')
    keys = [('hold_raw','По сценарию · до'), ('hold','По сценарию · после'), ('quiet_raw','Мало движения · до'), ('quiet','Мало движения · после')]
    rows = []
    for key, desc in keys:
        if key not in r:
            continue
        w = r[key]
        rows.append((desc, w['n'], w['constant'], fmt(w['radial'][0],3), fmt(w['radial'][1],3),
                     fmt(w['pp_x'][0],1)+' / '+fmt(w['pp_y'][0],1),fmt(w['changes'],2)+'%'))
    if rows:
        out.append(simple_table(['Участки', 'Окон', 'Без сдвига', 'σXY p50', 'σXY p90', 'Размах X / Y', 'Смена XY'], rows))
    else:
        out.append('<p>Недостаточно спокойных участков по 200 пакетов.</p>')
    if mo['longest']:
        z=mo['longest']
        out.append(f'<p>Дольше всего XY оставались одинаковыми с {fmt(z["t"],3)} с. Участок длился {fmt(z["ms"],3)} мс и содержал {fmt(z["samples"])} пакетов.</p>')
    source = 'входу фильтра' if 'pairs' in r else 'выходу фильтра'
    out.append(f'<p class="note">Доступно {fmt(r["usable_windows"])} неперекрывающихся окон по 200 пакетов. Участки с малым движением выбраны по {source}. Разброс σXY измерен в единицах планшета, размах показан по медиане.</p>')
    if 'pairs' not in r:
        out.append('<p class="rule">Нулевой разброс означает одинаковые координаты на выходе. Отличить неподвижную руку от удержания фильтром поможет парная запись.</p>')
    else:
        fixed=r['fixed_output']
        if fixed['runs']:
            out.append(f'<h3>Что происходило до фильтра при неизменных XY</h3><p>Найдено серий от 60 непрерывных парных измерений подряд — {fmt(fixed["runs"])}. Ниже показаны до пяти с наибольшим сдвигом среднего входа.</p>')
            out.append(simple_table(['Начало, с','Пакет','Измерений','Длина, мс','Сдвиг входа, ед.'],
                [(fmt(z['start'],4),fmt(z['seq']),fmt(z['samples']),fmt(z['duration_ms'],2),fmt(z['drift'],2)) for z in fixed['top']]))
            out.append('<p class="note">Внутри серии берём средние по 20 точкам. Сравниваем два последовательных блока с первым. Если направления расходятся максимум на 45°, берём меньшее смещение. Показываем максимум за серию. Шум тоже может сдвинуть среднее. Эти участки стоит сверить с движением руки.</p>')
        else:
            out.append('<p>Нет серий с одинаковыми выходными XY длиной от 60 непрерывных парных измерений.</p>')
    out.append('</section>')
    if 'pairs' in r:
        p = r['pairs']
        out.append(f'<section><h2>До и после фильтра</h2><p>Пригодно {fmt(p["usable"])} измерений из {fmt(c["PEN"])}. Отсечек {fmt(p["clipped"])}, полных повторов с тем же номером слота {fmt(p["repeats"])}.</p>')
        if r.get('moving'):
            out.append(simple_table(['Скорость, ед./отсчёт', 'Измерений', 'Отставание p50', 'Отставание p90', 'Поперечная ошибка p50'],
                                    [(f'{z["low"]}–{z["high"]}',fmt(z['n']),fmt(z['lag'][0],2),fmt(z['lag'][1],2),fmt(z['transverse'][0],2)) for z in r['moving']]))
        out.append('<p class="note">Оценка в отсчётах по прямой, построенной по 25 входным точкам вокруг текущей. На изгибах она зависит от формы траектории. Поперечная ошибка в единицах планшета. Измерение задержки до экрана требует отдельного эталона.</p></section>')
    if 'compare' in r:
        ab = r['compare']
        out.append(f'<section><h2>Фильтры v36 и v37 на одном входе</h2><p>Оба алгоритма получили одни и те же восстановленные XY. Для v{r["version"]} совпали {fmt(ab["exact"])} из {fmt(ab["n"])} выходных пар координат. Максимальное расхождение {ab["worst"]} ед.</p>')
        rows = []
        if ab.get('windows'):
            for k, s in [('radial','Медиана σXY, ед.'), ('p90','Разброс σXY p90, ед.'), ('changes','Смена XY, %')]:
                rows.append((s,fmt(ab['windows'])+' окон', *(fmt(x,3) for x in ab[k])))
        for z in ab['speed']:
            rows.append((f'Отставание при {z["low"]}–{z["high"]} ед./отсчёт', fmt(z['n'])+' точек', *(fmt(q,3) for q in z['lag'])))
            rows.append((f'Поперечная ошибка при {z["low"]}–{z["high"]} ед./отсчёт', fmt(z['n'])+' точек', *(fmt(q,3) for q in z['cross'])))
        if rows:
            out.append(simple_table(['Показатель', 'Выборка', 'v36', 'v37'], rows, True))
        out.append(f'<p class="note">Расчёт на ПК по непрерывным отрезкам. Первые {ab["warmup"]} отсчётов каждого отрезка пропущены для прогрева. Участки выбраны по входным данным. Медианное отставание дано в отсчётах, медиана модуля поперечной ошибки в единицах планшета. Оба показателя зависят от формы траектории и шума.</p></section>')
        if ab.get('corrections'):
            probes = ab['corrections']
            out.append(f'<section><h2>Модель микропоправки</h2><p>К {fmt(probes[0]["windows"])} спокойным участкам добавлены сдвиги по X и Y в обе стороны. В таблице показано, сколько отсчётов понадобилось до половины заданного сдвига.</p>')
            out.append(simple_table(['Сдвиг, ед.', 'Попыток', 'v36, медиана', 'v37, медиана', 'Не достигли за 160, v36 / v37'],
                [(fmt(z['size']), fmt(z['trials']), half_time(z,0), half_time(z,1), f'{z["misses"][0]} / {z["misses"][1]}') for z in probes]))
            out.append('<p class="note">Вычитается отклик на тот же вход без добавленного сдвига. Порог должен удерживаться пять отсчётов подряд. Окно наблюдения длится 160 отсчётов. Для каждого опыта взяты 300 предшествующих точек. Окна могут пересекаться. Это симуляция работы фильтра. Она не измеряет время от движения руки до изменения картинки.</p></section>')
    if r.get('phases'):
        out.append('<section><h2>Сценарий 90 секунд</h2>')
        out.append(simple_table(['Действие', 'Время, с', 'PEN', 'LEAVE'],
                                [(x['cue'],f'{x["begin"]}–{x["end"]}',fmt(x['pen']),x['leaves']) for x in r['phases']], True))
        out.append('<p class="note">Для удержания берутся все пригодные окна между 1-й и 14-й секундами без отбора по разбросу. Выполнение подсказок остаётся на усмотрение игрока.</p></section>')
    out.append('<section><h2>Дополнительные показатели</h2>')
    out.append(simple_table(['Показатель', 'p50', 'p95', 'p99', 'p99,9', 'Максимум'],
                            [('Интервал, мс',*[fmt(x/1000,4) for x in t['us']]), ('Шаг, ед.',*[fmt(x,2) for x in mo['step']])]))
    if r.get('exits'):
        out.append('<details><summary>Выходы из зоны</summary>')
        out.append(simple_table(['Время, с','Повторы перед LEAVE','От первого совпадения, мс'],
                                [(fmt(e['t'],4),e['equal'],fmt(e['elapsed_us']/1000,4)) for e in r['exits'][:50]]))
        out.append('<p class="note">Показано до 50 событий. Равенство отсчётов при неподвижном пере может увеличить длину серии.</p></details>')
    if 'immediate' in r:
        out.append(f'<p>Вызовов ReadFile с немедленным завершением {fmt(r["immediate"])}. Результат зависит от очереди и планирования Windows.</p>')
    out.append('<details><summary>Как считались показатели</summary>'
               '<p>LEAVE разрывает последовательность. Внутри неё учитываются все интервалы PEN, включая паузы дольше 15 мс. Средняя частота равна числу таких интервалов, делённому на их общую длительность.</p>'
               '<p>Спокойное окно длится 190–210 мс и содержит 200 последовательных PEN без пауз дольше 2,35 мс. Десять средних XY по 20 точек должны иметь суммарный размах √(ΔX² + ΔY²) не более 15 единиц. Разброс σXY равен √(σX² + σY²).</p>'
               '<p>Резкий возврат — два соседних шага от 20 единиц с интервалами 0,60–1,35 мс, после которых итоговое смещение не превышает четверти меньшего шага. Это повод посмотреть на траекторию.</p>'
               '<p>В парном режиме используются измерения без отсечек и с ожидаемым приращением двухбитного счётчика. Он не выявляет потерю числа кадров, кратного четырём.</p>'
               '</details></section>')
    out.append(f'<footer class="note">Локальный отчёт · Mini7 Logger · SHA-256 исходного CSV<br>{escape(r["sha256"])}</footer></main></body></html>')
    return ''.join(out)
