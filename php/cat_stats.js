(function () {
  'use strict';

  // ---------- Inställningar ----------
  const CONFIG = {
    tableBodySelector: '#table-body',   // <tbody> med kolumnerna: Date & Time, Moving Direction, Timestamp (ms)
    columns: { ts: 2, dir: 1 },         // kolumnindex (0 = första): Timestamp (ms) i kolumn 3, Moving Direction i kolumn 2
    statsContainerId: 'cat-stats',      // <div> där statistiken skrivs ut
    chartCanvasId: 'cat-chart',         // <canvas> för diagrammet (lägg i en div med fast höjd, position: relative)
    pieCanvasId: 'cat-pie-chart',       // <canvas> för cirkeldiagrammet (idag), också i en div med fast höjd
    utcOffsetHours: 1,                  // UTC+1
    longOutsideHours: 12,               // statuskortet får en amber etikett när katten varit ute längre än så här
    birthDate: [2020, 1, 25],           // Max födelsedag: år, månad, dag
    catImageUrl: 'max_the_cat.jpeg',         // bild på katten (hämtas bara om sidan saknar eget header-element)
    ageElementId: 'cat-age',            // <div> där åldern skrivs ut (valfritt)
    showVersion: true,                  // visa versionsnumret längst upp till höger
    trendEnabled: true,                 // visa trendlinjerna "Time Outside and Inside Over Time" under veckodiagrammet
    trendCanvasId: 'cat-trend-chart',   // valfri egen <canvas>; annars skapas sektionen av skriptet
    weatherEnabled: true,               // visa väder (kräver weather-widget.js bredvid sidan)
    weatherScriptUrl: 'weather-widget.js',
    weatherRefreshMs: 30 * 60 * 1000,   // hur ofta vädret hämtas om (SMHI uppdaterar timvis)
    // Uppdateringstakt (v6.0): varje del av sidan uppdateras bara så ofta som den kan ändras.
    // Ny eller ändrad data (från index.php via CatStats.dataChanged()) ritar om allt direkt.
    sensorPollMs: 1000,                 // IR-sensorrutan: hämtas varje sekund, ritas bara om när den ändrats
    timeRenderMs: 60000,                // tidsberoende delar (ago, dagens tider, cirkeldiagram, dagens tidslinje): på varje minutskifte
    weatherCheckMs: 60000,              // hur ofta det kontrolleras om vädret behöver hämtas om (se weatherRefreshMs)
    timelineEnabled: true,              // visa "Timeline – Last Seven Days" (inne/ute per dygn) under veckodiagrammet
    sensorStatusUrl: 'fetch_sensor_status.php',   // IR-sensorernas läge (fritt/blockerat), skrivs av main.py
    sensorIds: [0, 1],                  // sensorer som visas i rutan "IR sensors"
    sensorStaleMs: 15000,               // äldre data än så här (main.py skriver minst var 5:e s) visas som "no signal"
    mobileMaxWidth: 640,                // fönsterbredd (px) som räknas som mobil: då används mobilanpassad layout
    colors: {
      excursions: '#BDBDBD',                 // utflykter: samma grå i cirkeldiagrammets inre ring och i staplarna i Daily Summary
      excursionsOver: '#6B6B6B',             // mörkare grått för den del av inre ringen som överstiger ett varv (4 utflykter)
      warning: '#E8890C',                     // amber: katten har varit ute länge
      excursionsSolid: '#D6D6D6',            // ljusgrå vänsterkant på rutorna om utflykter
      inside: '#D96B43',
      outside: '#3B82F6',
      noData: 'repeating-linear-gradient(135deg, rgba(128,128,128,0.35) 0 3px, rgba(128,128,128,0.12) 3px 6px)',  // tidslinjen: före första observationen
      daylight: '#F2B100',                   // tidslinjen: streck från soluppgång till solnedgång
      future: 'rgba(128,128,128,0.10)',      // tidslinjen: resten av dagens dygn
      sensors: '#7C5CD6',                    // violett: vänsterkanten på rutan "IR sensors" (används inte till något annat)
      sensorFree: '#2f7d4f',                 // IR-sensor fri: grön etikett "FREE"
      sensorBlocked: '#b42318',              // IR-sensor blockerad: röd etikett "BLOCKED"
      sensorOffline: '#6B6B6B',              // ingen aktuell data: grå etikett "NO SIGNAL" / "NO DATA"
    },
    inkSecondary: '#666666',
    inkPrimary: getComputedStyle(document.documentElement).color || '#1a1a1a',
    gridColor: 'rgba(128,128,128,0.2)',
    highlightColor: 'rgba(59,130,246,0.15)',  // bakgrund för markerade rader i statistiken
    legendGap: 16,                      // extra avstånd (px) mellan förklaringstexterna och grafen
  };

  const OFF = CONFIG.utcOffsetHours * 3600000;
  const DAY = 86400000;
  const WEEKDAYS = ['Sun', 'Mon', 'Tue', 'Wed', 'Thu', 'Fri', 'Sat'];

  // ---------- Hjälpfunktioner ----------
  const pad = n => String(n).padStart(2, '0');
  const shifted = ms => new Date(ms + OFF);                       // läs med getUTC*() => tid i UTC+1
  const fmtDate = ms => { const d = shifted(ms); return `${pad(d.getUTCDate())}-${pad(d.getUTCMonth() + 1)}-${d.getUTCFullYear()}`; };
  const fmtDM = ms => { const d = shifted(ms); return `${pad(d.getUTCDate())}/${pad(d.getUTCMonth() + 1)}`; };
  const fmtClock = ms => { const d = shifted(ms); return `${pad(d.getUTCHours())}:${pad(d.getUTCMinutes())}:${pad(d.getUTCSeconds())}`; };
  const fmtDur = ms => {
    const s = Math.floor(ms / 1000);
    return `${Math.floor(s / 3600)} h ${pad(Math.floor((s % 3600) / 60))} min ${pad(s % 60)} s`;
  };
  const fmtHM = ms => { const m = Math.floor(ms / 60000); return `${Math.floor(m / 60)} h ${pad(m % 60)} min`; };  // utan sekunder
  const dayStart = ms => Math.floor((ms + OFF) / DAY) * DAY - OFF; // midnatt (UTC+1) för dygnet som ms ligger i

  const stateOf = dir =>
    (dir === 'ENTRY' || dir === 'ENTRANCE') ? 'INSIDE' :
    (dir === 'EXIT') ? 'OUTSIDE' : 'UNKNOWN';

  // ---------- Läs data ur tabellen ----------
  // ---------- Mobilanpassning ----------
  // Under CONFIG.mobileMaxWidth px används en mobillayout: smalare tabell, kompakt cirkeldiagram och liggande
  // stapeldiagram (en rad per dag). Skrivbordsvyn är oförändrad. Layouten byts automatiskt när fönstret ändras.
  const isMobile = () => window.innerWidth <= CONFIG.mobileMaxWidth;

  // Sätter höjden på diagrammets behållare i mobilläge och återställer den ursprungliga på skrivbord
  function setWrapHeight(canvas, mobileHeight) {
    const w = canvas && canvas.parentElement;
    if (!w) return;
    if (w.dataset.h0 === undefined) w.dataset.h0 = w.style.height || '';
    w.style.height = isMobile() ? mobileHeight + 'px' : w.dataset.h0;
  }

  function readEvents() {
    return [...document.querySelectorAll(`${CONFIG.tableBodySelector} tr`)]
      .map(tr => {
        const td = tr.querySelectorAll('td');
        if (td.length < 3) return null;
        const dirTd = td[CONFIG.columns.dir];
        const dir = (dirTd.dataset.dir || dirTd.textContent).trim().toUpperCase();   // data-dir = rårdata (ENTRY/EXIT), texten visas som IN/OUT
        return { ts: Number(td[CONFIG.columns.ts].textContent.trim()), dir, state: stateOf(dir) };
      })
      .filter(e => e && Number.isFinite(e.ts))
      .sort((a, b) => a.ts - b.ts);
  }

  // Antal utflykter (EXIT) i intervallet [from, to)
  const countExcursions = (events, from, to) =>
    events.filter(e => e.state === 'OUTSIDE' && e.ts >= from && e.ts < to).length;

  // Tid inne/ute i [from, to). Bara giltiga rader (ENTRY/EXIT) styr tillståndet,
  // och tillståndet bärs över från händelsen före intervallets början.
  function timeInStates(valid, from, to) {
    let inside = 0, outside = 0;
    for (let i = 0; i < valid.length; i++) {
      const a = Math.max(valid[i].ts, from);
      const b = Math.min(i + 1 < valid.length ? valid[i + 1].ts : to, to);
      if (b <= a) continue;
      if (valid[i].state === 'INSIDE') inside += b - a; else outside += b - a;
    }
    return { inside, outside };
  }

  // Längsta utflykt som började i [from, now]: från EXIT till nästa ENTRY (upprepade EXIT räknas som samma utflykt).
  // Pågår utflykten fortfarande räknas den fram till nu.
  function longestExcursion(valid, from, now) {
    let best = null;
    for (let i = 0; i < valid.length; i++) {
      const e = valid[i];
      if (e.state !== 'OUTSIDE' || e.ts < from || e.ts > now) continue;
      if (i > 0 && valid[i - 1].state === 'OUTSIDE') continue;
      let j = i + 1;
      while (j < valid.length && valid[j].state !== 'INSIDE') j++;
      const ongoing = j >= valid.length;
      const len = (ongoing ? now : valid[j].ts) - e.ts;
      if (!best || len > best.len) best = { start: e.ts, len, ongoing };
    }
    return best;
  }

  const fmtHMclock = ms => fmtClock(ms).slice(0, 5);               // hh:mm (UTC+1)

  // ---------- IR-sensorernas läge (rutan "IR sensors") ----------
  // Hämtas från CONFIG.sensorStatusUrl varje sekund. Varje sensor visas med en statusetikett: FREE (grön),
  // BLOCKED (röd) eller NO SIGNAL (grå, när main.py inte har skrivit på CONFIG.sensorStaleMs). Ordet bär
  // betydelsen, så etiketten går att läsa även utan färgseende.
  let sensorStatus = null, sensorLoading = false;

  function loadSensors() {
    if (!CONFIG.sensorStatusUrl || sensorLoading) return;
    sensorLoading = true;
    fetch(CONFIG.sensorStatusUrl, { cache: 'no-store' })
      .then(async r => {
        const text = await r.text();
        let d = null;
        try { d = JSON.parse(text); } catch (e) {}
        if (r.status === 404) throw new Error(`${CONFIG.sensorStatusUrl} not found (404)`);
        if (!r.ok) throw new Error((d && d.error) || `HTTP ${r.status} from ${CONFIG.sensorStatusUrl}`);
        if (!d) throw new Error(`${CONFIG.sensorStatusUrl} did not answer with JSON`);
        return d;
      })
      .then(d => { sensorStatus = d; })
      .catch(e => {
        if (!sensorStatus || sensorStatus.error !== e.message) console.warn('IR sensors:', e.message);
        sensorStatus = { error: e.message || 'request failed' };
      })
      .finally(() => {
        sensorLoading = false;
        // Rutan byts bara ut när det som syns har ändrats (sensorläge eller felmeddelande). Ändras bara tooltipen
        // (värde och tid för senaste skrivning, var 5:e s) uppdateras den på plats i stället.
        const html = sensorTile(isMobile());
        const el = document.getElementById('cat-sensors');
        if (!el || html === shownSensorHtml) return;
        const noTips = h => h.replace(/ title="[^"]*"/g, '');
        if (noTips(html) === noTips(shownSensorHtml)) {
          const tips = [...html.matchAll(/ title="([^"]*)"/g)].map(m => m[1]);
          el.querySelectorAll('[title]').forEach((n, i) => { if (tips[i] !== undefined) n.title = tips[i]; });
        } else {
          el.outerHTML = html;
        }
        shownSensorHtml = html;
      });
  }
  let shownSensorHtml = '';                                          // rutans HTML som syns just nu

  function sensorTile(mob) {
    const s = sensorStatus;
    const rows = s && !s.error && Array.isArray(s.sensors) ? s.sensors : [];
    const look = {
      free:    { word: 'FREE',      bg: CONFIG.colors.sensorFree },
      blocked: { word: 'BLOCKED',   bg: CONFIG.colors.sensorBlocked },
      stale:   { word: 'NO SIGNAL', bg: CONFIG.colors.sensorOffline },
      none:    { word: s ? 'NO DATA' : '…', bg: CONFIG.colors.sensorOffline },
    };
    const pill = (L, tip) =>
      `<span title="${tip}" style="justify-self:start;font-size:${mob ? 11 : 12}px;font-weight:700;letter-spacing:.04em;line-height:1.3;` +
      `padding:${mob ? '2px 8px' : '3px 9px'};border-radius:999px;color:#fff;background:${L.bg};white-space:nowrap;">${L.word}</span>`;
    const cells = CONFIG.sensorIds.map(id => {
      const r = rows.find(x => x.id === id);
      const kind = !r ? 'none'
        : (s.now_ms - r.updated_ms > CONFIG.sensorStaleMs) ? 'stale'
        : r.state === 'TRIG' ? 'blocked' : r.state === 'NO_TRIG' ? 'free' : 'none';
      const tip = `IR sensor ${id}` + (r ? ` · value ${r.value} · updated ${fmtClock(r.updated_ms)}, ${fmtDate(r.updated_ms)}` : '');
      return `<span style="font-size:${mob ? 13 : 15}px;font-weight:700;white-space:nowrap;">Sensor ${id}</span>` + pill(look[kind], tip);
    }).join('');
    // Skrivbord: en sensor per rad. Mobil (egen rad i full bredd): sensorerna bredvid varandra.
    const cols = mob ? CONFIG.sensorIds.map(() => 'auto auto').join(' ') : 'auto auto';
    // Förklaring när det saknas data, så att felet syns direkt i rutan
    const why = !s ? '' : s.error ? s.error
      : !rows.length ? 'the table sensor_status is empty – is main.py v1.1 running?' : '';
    const whyHtml = why ? `<div style="font-size:${mob ? 10.5 : 11}px;opacity:.7;margin-top:6px;line-height:1.35;overflow-wrap:anywhere;">${why.replace(/</g, '&lt;')}</div>` : '';
    return `<div id="cat-sensors" style="flex:1 1 ${mob ? '100%' : '140px'};min-width:0;border-left:4px solid ${CONFIG.colors.sensors};background:rgba(128,128,128,0.1);border-radius:8px;padding:${mob ? '8px 8px' : '10px 12px'};">` +
      `<div style="font-size:${mob ? 11 : 12}px;opacity:.7;">IR sensors</div>` +
      `<div style="display:grid;grid-template-columns:${cols};justify-content:start;align-items:center;gap:${mob ? '4px 10px' : '6px 12px'};margin-top:${mob ? 5 : 6}px;">` +
      cells + `</div>` + whyHtml + `</div>`;
  }

  // ---------- Statistik ----------
  function renderStats(events, nowMs) {
    const el = document.getElementById(CONFIG.statsContainerId);
    if (!el) return;

    const valid = events.filter(e => e.state !== 'UNKNOWN');
    const last = events[events.length - 1];
    const todayStart = dayStart(nowMs);
    const daysSinceMon = (shifted(todayStart).getUTCDay() + 6) % 7;  // måndag = veckostart
    const weekStart = todayStart - daysSinceMon * DAY;
    const t = timeInStates(valid, todayStart, nowMs);
    const w = timeInStates(valid, weekStart, nowMs);
    // Förra veckan och genomsnittsvecka: bara hela veckor (mån–sön) som ligger helt inom datat
    const firstTs = valid.length ? valid[0].ts : null;
    const prevStart = weekStart - 7 * DAY;
    const prev = (firstTs !== null && firstTs <= prevStart) ? timeInStates(valid, prevStart, weekStart) : null;
    let sumIn = 0, sumOut = 0, sumExc = 0, nWeeks = 0;
    let sumInP = 0, sumOutP = 0, sumExcP = 0;                        // snitt vid samma punkt i veckan
    const elapsed = nowMs - weekStart;
    if (firstTs !== null) {
      const ds = dayStart(firstTs);
      let s = ds - ((shifted(ds).getUTCDay() + 6) % 7) * DAY;
      if (s < firstTs) s += 7 * DAY;
      for (; s + 7 * DAY <= weekStart; s += 7 * DAY) {
        const r = timeInStates(valid, s, s + 7 * DAY);
        sumIn += r.inside; sumOut += r.outside; nWeeks++;
        sumExc += countExcursions(events, s, s + 7 * DAY);
        const rp = timeInStates(valid, s, s + elapsed);
        sumInP += rp.inside; sumOutP += rp.outside; sumExcP += countExcursions(events, s, s + elapsed);
      }
    }
    // Förra veckan och snittvecka: timmar + minuter med en decimal (ingen sekunddata)
    const fmtDurMin = ms => {
      const t = Math.round(ms / 60000 * 10) / 10;
      const h = Math.floor(t / 60);
      return `${h} h ${(t - h * 60).toFixed(1)} min`;
    };
    const dur = ms => (ms === null ? '–' : fmtDurMin(ms));
    const avgExc = nWeeks ? String(Math.round(sumExc / nWeeks)) : '–';
    const avgOut = dur(nWeeks ? sumOut / nWeeks : null);
    const avgIn = dur(nWeeks ? sumIn / nWeeks : null);

    // ---- Layout: statuskort, rutor för idag, veckojämförelse, sidfot ----
    const stateColor = { INSIDE: CONFIG.colors.inside, OUTSIDE: CONFIG.colors.outside, UNKNOWN: '#8a8a8a' };
    const lastValid = valid.length ? valid[valid.length - 1] : null;   // status utgår från senaste giltiga ENTRY/EXIT (INVALID ignoreras)
    const state = lastValid ? lastValid.state : 'UNKNOWN';
    const sinceMs = lastValid ? nowMs - lastValid.ts : 0;
    const longOut = state === 'OUTSIDE' && sinceMs > CONFIG.longOutsideHours * 3600000;
    const fmtAgo = ms => { const m = Math.floor(ms / 60000); return `${Math.floor(m / 60)} h ${pad(m % 60)} min`; };

    const mob = isMobile();
    // Rutans bakgrund följer alltid aktuellt läge (inne/ute). "Ute länge" visas som en amberfärgad etikett i rutan,
    // eftersom amber som bakgrund var nästan omöjlig att skilja från inne-färgen.
    const longBadge = longOut
      ? ` <span style="display:inline-block;vertical-align:middle;margin-left:8px;background:${CONFIG.colors.warning};color:#fff;font-size:${mob ? 13 : 14}px;font-weight:700;letter-spacing:.02em;padding:3px 10px;border-radius:999px;">out ${CONFIG.longOutsideHours}+ h</span>`
      : '';
    const statusCard = `<div style="width:100%;box-sizing:border-box;background:${stateColor[state]};color:#fff;border-radius:12px;padding:${mob ? '14px' : '16px 18px'};margin-bottom:12px;">` +
      `<div style="font-size:12px;opacity:.85;letter-spacing:.06em;">CURRENT STATUS</div>` +
      `<div style="font-size:32px;font-weight:700;line-height:1.2;">${state}${longBadge}</div>` +
      `<div style="font-size:13px;opacity:.92;">${lastValid ? `Last passage ${fmtClock(lastValid.ts)}, ${fmtDate(lastValid.ts)} · ${fmtAgo(sinceMs)} ago` : 'No data'}</div></div>`;

    const tile = (label, value, color, note) =>
      `<div style="flex:1 1 ${mob ? 84 : 140}px;min-width:0;border-left:4px solid ${color};background:rgba(128,128,128,0.1);border-radius:8px;padding:${mob ? '8px 8px' : '10px 12px'};">` +
      `<div style="font-size:${mob ? 11 : 12}px;opacity:.7;">${label}</div><div style="font-size:${mob ? 15 : 22}px;font-weight:700;white-space:nowrap;">${value}</div>` +
      (note ? `<div style="font-size:${mob ? 10.5 : 12}px;opacity:.7;margin-top:2px;">${note}</div>` : '') + `</div>`;
    const rowStyle = `width:100%;box-sizing:border-box;display:flex;flex-wrap:wrap;gap:${mob ? 6 : 10}px;`;
    const todayRow = `<div style="${rowStyle}margin-bottom:${mob ? 6 : 10}px;">` +
      tile('Excursions today', countExcursions(events, todayStart, nowMs + 1), CONFIG.colors.excursionsSolid) +
      tile('Time outside today', fmtHM(t.outside), CONFIG.colors.outside) +
      tile('Time inside today', fmtHM(t.inside), CONFIG.colors.inside) + `</div>`;

    // Andra raden: första ut / sista in idag, längsta utflykt idag och IR-sensorernas läge
    const todayValid = valid.filter(e => e.ts >= todayStart && e.ts <= nowMs);
    const firstOut = todayValid.find(e => e.state === 'OUTSIDE');
    const lastIn = [...todayValid].reverse().find(e => e.state === 'INSIDE');
    const lx = longestExcursion(valid, todayStart, nowMs);
    const todayRow2 = `<div style="${rowStyle}margin-bottom:16px;">` +
      tile('First out / last in today', `${firstOut ? fmtHMclock(firstOut.ts) : '–'} / ${lastIn ? fmtHMclock(lastIn.ts) : '–'}`, CONFIG.colors.excursionsSolid) +
      tile('Longest excursion today', lx ? fmtHM(lx.len) : '–', CONFIG.colors.outside,
        lx ? `from ${fmtHMclock(lx.start)}${lx.ongoing ? ' · ongoing' : ''}` : 'no excursion yet') +
      (CONFIG.sensorStatusUrl ? (shownSensorHtml = sensorTile(mob)) : '') +
      `</div>`;

    // Pil: veckans värde jämfört med snittveckan vid samma punkt i veckan (±10 % = ≈)
    const arrow = (v, ref) => (!ref ? '' : Math.abs(v / ref - 1) < 0.1 ? ' ≈' : v > ref ? ' ▲' : ' ▼');
    const pace = nWeeks ? { exc: sumExcP / nWeeks, out: sumOutP / nWeeks, inn: sumInP / nWeeks } : null;
    const excW = countExcursions(events, weekStart, nowMs + 1);
    const th = mob ? 'text-align:right;padding:5px 3px;font-weight:600;font-size:10.5px;line-height:1.2;vertical-align:bottom;'
                   : 'text-align:right;padding:6px 8px;font-weight:600;white-space:nowrap;';
    const td = 'text-align:right;border-top:1px solid rgba(128,128,128,0.25);white-space:nowrap;' + (mob ? 'padding:6px 3px;font-size:11px;' : 'padding:6px 8px;');
    const muted = 'opacity:.6;';
    const wkRow = (label, cur, curRef, prevV, avgV, tip) =>
      `<tr><td style="${td}text-align:left;">${label}</td>` +
      `<td style="${td}font-weight:600;" title="${tip}">${cur}${curRef}</td>` +
      `<td style="${td}${muted}">${prevV}</td><td style="${td}${muted}">${avgV}</td></tr>`;
    const weekTable = `<div style="width:100%;overflow-x:auto;"><table style="width:100%;border-collapse:collapse;font-size:${mob ? 11 : 14}px;">` +
      `<tr><th style="${th}text-align:left;"></th><th style="${th}">This week</th>` +
      `<th style="${th}${muted}">Previous week</th><th style="${th}${muted}">Average week</th></tr>` +
      wkRow('Excursions', excW, arrow(excW, pace && pace.exc), prev ? countExcursions(events, prevStart, weekStart) : '–', avgExc,
        pace ? `Average at this point of the week: ${pace.exc.toFixed(1)}` : '') +
      wkRow('Time outside', fmtHM(w.outside), arrow(w.outside, pace && pace.out), dur(prev ? prev.outside : null), avgOut,
        pace ? `Average at this point of the week: ${fmtDurMin(pace.out)}` : '') +
      wkRow('Time inside', fmtHM(w.inside), arrow(w.inside, pace && pace.inn), dur(prev ? prev.inside : null), avgIn,
        pace ? `Average at this point of the week: ${fmtDurMin(pace.inn)}` : '') +
      `</table></div>`;

    // Förklaring av symbolerna i kolumnen "This week" (visas när det finns en snittvecka att jämföra med)
    // Trianglarna i förklaringen ritas med CSS (inte som teckensnittsglyf) så att deras vänsterkant är exakt och oberoende av teckensnitt
    const tri = up => `<span style="display:inline-block;width:.78em;height:.68em;background:currentColor;margin-right:.35em;vertical-align:-.02em;clip-path:polygon(${up ? '50% 0,100% 100%,0 100%' : '0 0,100% 0,50% 100%'});"></span>`;
    const weekLegend = pace
      ? `<div style="font-size:${mob ? 10.5 : 12}px;opacity:.6;margin-top:8px;line-height:1.5;padding-left:${mob ? 3 : 8}px;">` +
        `<div><span style="white-space:nowrap;">${tri(true)}above average</span> &nbsp;·&nbsp; <span style="white-space:nowrap;">${tri(false)}below average</span> &nbsp;·&nbsp; <span style="white-space:nowrap;">≈ about average (within ±10&nbsp;%)</span></div>` +
        `<div style="margin-left:calc(1px - 0.06em);">Compared with an average week at the same point of the week.</div></div>`
      : '';

    const footer = `<div style="font-size:12px;opacity:.6;margin-top:10px;">Updated ${fmtClock(nowMs)}, ${fmtDate(nowMs)}</div>`;
    el.innerHTML = statusCard + todayRow + todayRow2 + weekTable + weekLegend + footer;
  }

  // ---------- Cirkeldiagram (idag) ----------
  // Yttre ring: tid ute / tid inne (etiketter utanför med tid och procent).
  // Inre ring: antal utflykter, där ett helt varv = 4 utflykter. Siffran i mitten visar antalet.
  let pie = null;
  let pieExcursions = 0;
  let pieRaw = [0, 0];                                               // tid ute / inne idag (ms)
  let pieOrder = [0, 1];                                             // ordning på tårtbitarna i varvet (0 = ute, 1 = inne); den som katten är i just nu kommer först
  const PIE_LABELS = ['Time outside today', 'Time inside today'];
  const pieColors = () => [CONFIG.colors.outside, CONFIG.colors.inside];
  const pieVis = [true, true];                                       // vilka tårtbitar som är synliga (förklaringens rutor)
  let pieRingVisible = true;
  let pieBg = '#ffffff';
  const EXC_PER_LAP = 4;

  // Bakgrundsfärgen bakom diagrammet (används för de tunna mellanrummen mellan fälten)
  function cardBg(el) {
    for (let n = el; n; n = n.parentElement) {
      const bg = getComputedStyle(n).backgroundColor;
      if (bg && bg !== 'transparent' && !/rgba\(\s*0,\s*0,\s*0,\s*0\s*\)/.test(bg)) return bg;
    }
    return '#ffffff';
  }

  const pieDonut = {
    id: 'pieDonut',
    afterDatasetsDraw(ch) {
      const arcs = ch.getDatasetMeta(0).data;
      if (!arcs.length) return;
      const c = ch.ctx;
      const cx = arcs[0].x, cy = arcs[0].y, R = arcs[0].outerRadius;
      const data = ch.data.datasets[0].data;
      const colors = ch.data.datasets[0].backgroundColor;
      const total = data[0] + data[1];                                // ute + inne (andel i etiketterna räknas på tid som gått)
      c.save();

      // Etiketter med ledlinje i fältets färg. Placeringen är dynamisk: varje etikett hamnar på sidan av cirkeln där
      // dess fält ligger, hålls inom ringens höjd (tar ingen plats ovanför/under) och flyttas isär om de krockar.
      const fs = isMobile() ? 12 : 15;                                  // etikettstorlek (mindre på mobil)
      c.font = `bold ${fs}px sans-serif`;
      c.textBaseline = 'middle';
      const gap = Math.max(6, R * 0.04), halfH = fs + 4, yMax = R - halfH;
      const labels = [];
      arcs.forEach((arc, i) => {
        if (i > 1 || !total || !data[i]) return;                         // ingen etikett för den tomma delen av dygnet
        // Fästpunkten väljs dynamiskt någonstans på själva tårtbiten: den vinkel inom biten som ligger närmast mitten
        // men inte för högt upp/långt ner, så att etiketten ryms inom ringens höjd.
        const sMax = Math.max(0.5, Math.min(0.9, (yMax - 10) / (R + gap))), mid = (arc.startAngle + arc.endAngle) / 2, span = arc.endAngle - arc.startAngle;
        const padA = Math.min(0.06, span / 4);
        let a = null, best = Infinity;
        for (let k = 0; k <= 72; k++) {
          const t = arc.startAngle + padA + (span - 2 * padA) * k / 72;
          const pen = (Math.abs(Math.sin(t)) > sMax ? 100 + Math.abs(Math.sin(t)) : 0) + Math.abs(t - mid);
          if (pen < best) { best = pen; a = t; }
        }
        const side = Math.abs(Math.cos(a)) < 0.01 ? (Math.sin(a) > 0 ? 1 : -1) : (Math.cos(a) > 0 ? 1 : -1);   // rakt upp -> vänster, rakt ner -> höger
        const x1 = cx + Math.cos(a) * (R + gap), y1 = cy + Math.sin(a) * (R + gap);
        const vs = (y1 - cy) >= 0 ? 1 : -1;
        const room = yMax - Math.abs(y1 - cy);
        const want = (y1 - cy) + vs * Math.max(0, Math.min(R * 0.14, room));                     // snett utåt så långt höjden räcker
        labels.push({ i, side, x1, y1, y: Math.max(-yMax, Math.min(yMax, want)) });
      });
      [1, -1].forEach(sd => {                                           // undvik överlapp mellan etiketter på samma sida
        const L = labels.filter(l => l.side === sd).sort((p, q) => p.y - q.y);
        const minD = 2 * halfH + 2;
        for (let k = 1; k < L.length; k++) if (L[k].y - L[k - 1].y < minD) L[k].y = L[k - 1].y + minD;
        for (let k = L.length - 1; k >= 0; k--) {
          if (L[k].y > yMax) L[k].y = yMax;
          if (k < L.length - 1 && L[k + 1].y - L[k].y < minD) L[k].y = L[k + 1].y - minD;
        }
      });
      labels.forEach(l => {
        const y2 = cy + l.y;
        // Etikettens innersta hörn (närmast ringens mitt) måste ligga utanför ringen, annars täcker texten fältet:
        // flytta därför etiketten sidledes tills den ligger fri från ringen på just den höjden.
        const yIn = Math.max(0, Math.abs(l.y) - halfH);
        const xRing = Math.sqrt(Math.max(0, (R + gap) ** 2 - yIn ** 2));
        const xOff = Math.max(Math.abs(l.x1 - cx) + Math.max(8, Math.abs(y2 - l.y1)), xRing + 2);
        const x2 = cx + l.side * xOff;
        c.strokeStyle = colors[l.i];
        c.lineWidth = 2;
        c.beginPath(); c.moveTo(l.x1, l.y1); c.lineTo(x2, y2); c.stroke();
        c.fillStyle = colors[l.i];
        c.textAlign = l.side > 0 ? 'left' : 'right';
        const tx = x2 + l.side * 6;
        c.fillText(fmtHM(data[l.i]), tx, y2 - fs * 0.6);
        c.fillText(`(${(data[l.i] / total * 100).toFixed(1)}%)`, tx, y2 + fs * 0.6);
      });

      // Inre ring: utflykter. Ett varv = 4 utflykter (5 utflykter = 1 1/4 varv).
      if (pieRingVisible) {
        const r2 = R * 0.65, r1 = R * 0.49, rm = (r1 + r2) / 2;
        const n = pieExcursions;
        const rem = n % EXC_PER_LAP;
        const frac = n === 0 ? 0 : (rem === 0 ? 1 : rem / EXC_PER_LAP);
        const a0 = -Math.PI / 2, a1 = a0 + Math.PI * 2 * frac;
        c.lineWidth = r2 - r1;
        c.lineCap = 'butt';
        c.strokeStyle = 'rgba(128,128,128,0.15)';                                                // bana
        c.beginPath(); c.arc(cx, cy, rm, 0, Math.PI * 2); c.stroke();
        // Första varvet (1-4 utflykter) i ljusgrått; den del som överstiger 4 utflykter ritas ovanpå i mörkare grått
        const f1 = Math.min(n, EXC_PER_LAP) / EXC_PER_LAP;
        if (f1 > 0) {
          c.strokeStyle = CONFIG.colors.excursions;
          c.beginPath(); c.arc(cx, cy, rm, a0, a0 + Math.PI * 2 * f1); c.stroke();
        }
        if (n > EXC_PER_LAP) {
          c.strokeStyle = CONFIG.colors.excursionsOver;
          c.beginPath(); c.arc(cx, cy, rm, a0, a1); c.stroke();
        }
        c.strokeStyle = pieBg;                                                                   // tunna skiljelinjer
        c.lineWidth = 3;
        [a0, a1].forEach(a => {
          c.beginPath();
          c.moveTo(cx + Math.cos(a) * r1, cy + Math.sin(a) * r1);
          c.lineTo(cx + Math.cos(a) * r2, cy + Math.sin(a) * r2);
          c.stroke();
        });
        // Etikett i mitten, samma stil som etiketterna runt yttre ringen: fet text i samma mörkgrå färg som delen
        // av inre ringen som överstiger 4 utflykter, med en ledlinje till inre ringen ("2 excursions" / "1 excursion").
        const grey = CONFIG.colors.excursionsOver;
        const fsx = isMobile() ? 12 : 15;
        const txt = `${n} ${n === 1 ? 'excursion' : 'excursions'}`;
        c.font = `bold ${fsx}px sans-serif`;
        c.textAlign = 'center';
        c.textBaseline = 'middle';
        c.fillStyle = grey;
        // Mobil: ryms inte hela texten i hålet i mitten delas den upp på två rader (siffran överst, "excursions" under)
        const word = n === 1 ? 'excursion' : 'excursions';
        const lh = fsx * 1.2;
        const split = isMobile() && c.measureText(txt).width > 2 * r1 - 10;
        if (split) {
          c.fillText(String(n), cx, cy - lh / 2);
          c.fillText(word, cx, cy + lh / 2);
        } else {
          c.fillText(txt, cx, cy);
        }
        // Ledlinjen pekar på mitten av den senast ritade delen av inre ringen (utan utflykter: snett nedåt höger)
        const lastFrac = n > EXC_PER_LAP ? frac : f1;
        let aL = n === 0 ? Math.PI / 4 : a0 + Math.PI * lastFrac;
        if (lastFrac === 0.5) aL = Math.PI / 4;                                                  // halvt varv: snett nedåt, annars ser linjen ut som ett minustecken efter texten
        if (split && n > 0 && lastFrac * Math.PI * 2 > 0.4) {
          // Tvåradig etikett är hög och smal: peka mer lodrätt (inom den ritade delen av ringen) så att linjen får plats
          let bestS = -1;
          for (let k = 0; k <= 30; k++) {
            const t = a0 + 0.2 + (Math.PI * 2 * lastFrac - 0.4) * k / 30;
            if (Math.abs(Math.sin(t)) > bestS) { bestS = Math.abs(Math.sin(t)); aL = t; }
          }
        }
        const dx = Math.cos(aL), dy = Math.sin(aL);
        const tw = split ? c.measureText(word).width : c.measureText(txt).width;
        const th = split ? lh / 2 + fsx / 2 : fsx / 2;                                                       // halva textblockets höjd
        const tRay = Math.min((tw / 2 + 4) / Math.max(Math.abs(dx), 1e-6), (th + 4) / Math.max(Math.abs(dy), 1e-6));
        const eRay = r1 - Math.max(4, R * 0.04);                                                // litet avstånd till ringen
        if (eRay > tRay + 4) {
          c.strokeStyle = grey;
          c.lineWidth = 2;
          c.beginPath(); c.moveTo(cx + dx * tRay, cy + dy * tRay); c.lineTo(cx + dx * eRay, cy + dy * eRay); c.stroke();
        }
      }
      c.restore();
    },
  };

  // Roterar donuten så att Time outside har sin mitt nere till höger (Time inside hamnar då uppe till vänster)
  // Yttre ringen: ett helt varv = ett dygn (24 h). Tårtbitarna (ute, inne) växer allteftersom dygnet går; resten av
  // varvet (tid som inte har hänt än) är tom. Dold tårtbit blir 0 i stället för att resten skalas om.
  function pieData() {
    const rest = Math.max(0, DAY - pieRaw[0] - pieRaw[1]);
    const v = [pieVis[0] ? pieRaw[0] : 0, pieVis[1] ? pieRaw[1] : 0];
    return [v[pieOrder[0]], v[pieOrder[1]], rest];
  }

  function updatePie() {
    const ds = pie.data.datasets[0], col = pieColors();
    ds.data = pieData();
    ds.backgroundColor = [col[pieOrder[0]], col[pieOrder[1]], 'rgba(128,128,128,0.15)'];
    pie.data.labels = [PIE_LABELS[pieOrder[0]], PIE_LABELS[pieOrder[1]], 'Rest of the day'];
    const mob = isMobile();                                         // mobil: smalare sidomarginal så att ringen får plats
    pie.options.layout.padding = mob ? { top: 6, bottom: 6, left: 72, right: 72 } : { top: 10, bottom: 10, left: 130, right: 130 };
    setWrapHeight(pie.canvas, 280);
    pie.options.rotation = 0;                                       // första tårtbiten (Time outside) startar vid 90° (klockan 12), medurs
    pie.update('none');                                             // ingen animation: sidan uppdateras varje sekund
  }

  function renderPie(events, nowMs) {
    const canvas = document.getElementById(CONFIG.pieCanvasId);
    if (!canvas || typeof Chart === 'undefined') return;

    const valid = events.filter(e => e.state !== 'UNKNOWN');
    const t = timeInStates(valid, dayStart(nowMs), nowMs);
    pieExcursions = countExcursions(events, dayStart(nowMs), nowMs + 1);
    pieRaw = [t.outside, t.inside];
    // Katten är ute just nu: Time inside kommer först i varvet och Time outside sist (den pågående biten växer sist). Annars tvärtom.
    const lastValid = valid.length ? valid[valid.length - 1] : null;
    pieOrder = lastValid && lastValid.state === 'OUTSIDE' ? [1, 0] : [0, 1];
    const data = pieData();

    if (pie) {
      updatePie();
      return;
    }

    pieBg = cardBg(canvas);
    pie = new Chart(canvas, {
      type: 'doughnut',
      plugins: [pieDonut],
      data: {
        labels: ['Time outside today', 'Time inside today', 'Rest of the day'],
        datasets: [{
          data,
          backgroundColor: [CONFIG.colors.outside, CONFIG.colors.inside, 'rgba(128,128,128,0.15)'],   // sista = tomma delen av dygnet
          borderColor: pieBg,
          borderWidth: 3,
        }],
      },
      options: {
        responsive: true,
        maintainAspectRatio: false,
        cutout: '72%',
        rotation: 0,
        layout: { padding: { top: 10, bottom: 10, left: 130, right: 130 } },
        plugins: {
          legend: { display: false },                                 // egen HTML-förklaring med ikryssningsrutor
          tooltip: { filter: item => item.dataIndex < 2, callbacks: { label: ctx => `${ctx.label}: ${fmtDur(ctx.parsed)}` } },
        },
      },
    });
    updatePie();
    const items = PIE_LABELS.map((label, i) => ({ label, color: pieColors()[i] }));
    items.push({ label: `Number of excursions today (1 circle = ${EXC_PER_LAP} excursions)`, color: CONFIG.colors.excursions });
    buildLegend(canvas, items, (i, on) => {
      if (i === items.length - 1) pieRingVisible = on;               // inre ringen och siffran i mitten
      else pieVis[i] = on;
      updatePie();
    });
  }

  // ---------- Diagram (senaste 7 dagarna) ----------
  let chart = null;

  const valueLabels = {
    id: 'valueLabels',
    afterDatasetsDraw(ch) {
      const c = ch.ctx;
      c.save();
      c.fillStyle = CONFIG.inkPrimary;
      const horiz = ch.options.indexAxis === 'y';                       // liggande staplar (mobil): värdet vid stapelns ände
      c.font = horiz ? '10px sans-serif' : '11px sans-serif';
      c.textAlign = horiz ? 'left' : 'center';
      c.textBaseline = horiz ? 'middle' : 'alphabetic';
      ch.data.datasets.forEach((d, i) => {
        if (!ch.isDatasetVisible(i)) return;
        ch.getDatasetMeta(i).data.forEach((bar, j) => {
          const v = d.data[j];
          const txt = d._int ? String(v) : Number(v).toFixed(1);
          if (horiz) c.fillText(txt, bar.x + 4, bar.y);
          else c.fillText(txt, bar.x, bar.y - 4);
        });
      });
      c.restore();
    },
  };

  function buildWeekData(events, nowMs) {
    const valid = events.filter(e => e.state !== 'UNKNOWN');
    const todayStart = dayStart(nowMs);
    const labels = [], dates = [], exc = [], inside = [], outside = [];
    for (let d = 6; d >= 0; d--) {
      const from = todayStart - d * DAY;
      const to = Math.min(from + DAY, nowMs);                       // dagens stapel räknas fram till nu
      const t = timeInStates(valid, from, to);
      labels.push(`${WEEKDAYS[shifted(from).getUTCDay()]} ${fmtDM(from)}`);
      dates.push(shifted(from).toISOString().slice(0, 10));
      exc.push(countExcursions(events, from, from + DAY));
      inside.push(Math.round(t.inside / 3.6e5) / 10);               // timmar, 1 decimal
      outside.push(Math.round(t.outside / 3.6e5) / 10);
    }
    return { labels, dates, exc, inside, outside };
  }

  // HTML-förklaring med ikryssningsrutor (ingen färgad ruta): rutans färg = stapelns/tårtbitens färg.
  // Kryssa i/ur för att visa/dölja respektive kategori.
  function buildLegend(canvas, items, onToggle) {
    const box = document.createElement('div');
    box.style.cssText = `display:flex;flex-wrap:wrap;gap:${isMobile() ? '6px 14px' : '16px'};margin-bottom:${CONFIG.legendGap}px;font-size:12px;color:${CONFIG.inkSecondary};`;
    box.dataset.catLegend = canvas.id;
    items.forEach((it, i) => {
      const label = document.createElement('label');
      label.style.cssText = 'display:flex;align-items:center;gap:6px;cursor:pointer;';
      const cb = document.createElement('input');
      cb.type = 'checkbox';
      cb.checked = true;
      cb.style.margin = '0';
      cb.style.accentColor = it.color;
      cb.addEventListener('change', () => onToggle(i, cb.checked));
      label.append(cb, document.createTextNode(it.label));
      box.appendChild(label);
    });
    const anchor = canvas.parentElement;                              // div med fast höjd runt canvas
    anchor.parentElement.querySelectorAll(`[data-cat-legend="${canvas.id}"]`).forEach(n => n.remove());   // ersätt ev. gammal förklaring
    anchor.parentElement.insertBefore(box, anchor);
  }

  let chartMode = null;                                              // true = mobil (liggande staplar), false = skrivbord

  function renderChart(events, nowMs) {
    const canvas = document.getElementById(CONFIG.chartCanvasId);
    if (!canvas || typeof Chart === 'undefined') return;

    const mob = isMobile();
    const { labels, dates, exc, inside, outside } = buildWeekData(events, nowMs);
    weekDates = dates;
    // Höger axel: multipel av 4 så att rutnätet linjerar med vänster axel (0–24 h, 4 intervall)
    const y1max = Math.max(4, Math.ceil(Math.max(...exc) / 4) * 4);

    // Skrivbord: vertikala staplar (timmar till vänster, utflykter till höger). Mobil: liggande staplar, en rad per
    // dag (timmar längst ner, utflykter längst upp), så att staplarna blir tjocka och läsbara i smalt fönster.
    const idKey = mob ? 'xAxisID' : 'yAxisID', hAx = mob ? 'x' : 'y', eAx = mob ? 'x1' : 'y1';
    const datasets = [
      { label: `Time outside, hours (${mob ? 'bottom' : 'left'} axis)`, data: outside, backgroundColor: CONFIG.colors.outside, [idKey]: hAx },
      { label: `Time inside, hours (${mob ? 'bottom' : 'left'} axis)`, data: inside, backgroundColor: CONFIG.colors.inside, [idKey]: hAx },
      { label: `Number of excursions (${mob ? 'top' : 'right'} axis)`, data: exc, backgroundColor: CONFIG.colors.excursions, [idKey]: eAx, _int: true },
    ];
    setWrapHeight(canvas, 540);

    if (chart && chartMode === mob) {
      chart.data.labels = labels;
      chart.data.datasets.forEach((ds, i) => { ds.data = datasets[i].data; });
      chart.options.layout.padding.right = mob ? 26 + (weatherDays ? WX_COL : 0) : 0;
      chart.options.scales[eAx].max = y1max;
      chart.options.scales[eAx].ticks.stepSize = y1max / 4;
      chart.update('none');
      return;
    }
    if (chart) { chart.destroy(); chart = null; }                     // läget har bytts (mobil <-> skrivbord): bygg om
    chartMode = mob;
    document.querySelectorAll('[data-cat-wx]').forEach(n => n.remove());
    wxKey = '';

    const axisTitle = text => ({ display: true, text, color: CONFIG.inkSecondary, font: { size: 11 } });
    const tick = { color: CONFIG.inkSecondary, font: { size: 11 } };
    const scales = mob ? {
      y: { grid: { display: false }, ticks: tick },
      x: {
        position: 'bottom', min: 0, max: 24,
        ticks: { ...tick, stepSize: 6 }, grid: { color: CONFIG.gridColor }, title: axisTitle('hours'),
      },
      x1: {
        position: 'top', min: 0, max: y1max,
        ticks: { ...tick, stepSize: y1max / 4 }, grid: { display: false }, title: axisTitle('excursions'),
      },
    } : {
      x: { grid: { display: false }, ticks: tick },
      y: {
        position: 'left', min: 0, max: 24,
        ticks: { stepSize: 6, color: CONFIG.inkSecondary, font: { size: 11 } },
        grid: { color: CONFIG.gridColor },
        title: axisTitle('hours'),
      },
      y1: {
        position: 'right', min: 0, max: y1max,
        ticks: { stepSize: y1max / 4, color: CONFIG.inkSecondary, font: { size: 11 } },
        grid: { display: false },
        title: axisTitle('excursions'),
      },
    };
    chart = new Chart(canvas, {
      type: 'bar',
      plugins: [valueLabels, wxPlugin],
      data: { labels, datasets },
      options: {
        indexAxis: mob ? 'y' : 'x',
        responsive: true,
        maintainAspectRatio: false,
        layout: { padding: mob ? { top: 4, right: 26 + (weatherDays ? WX_COL : 0) } : { top: 16 } },
        plugins: {
          legend: { display: false },                                   // egen HTML-förklaring med ikryssningsrutor
        },
        scales,
        datasets: { bar: mob ? { borderRadius: 3, maxBarThickness: 16, barPercentage: 0.92, categoryPercentage: 0.86 }
                             : { borderRadius: 4, maxBarThickness: 22 } },
      },
    });
    buildLegend(canvas, chart.data.datasets.map(ds => ({ label: ds.label, color: ds.backgroundColor })), (i, on) => {
      chart.setDatasetVisibility(i, on);
      chart.update();
    });
  }

  // ---------- Ålder: år, månader, dagar sedan födelsedagen ----------
  // ---------- Rubrik: kattbild, CAT OBSERVER, MAX och ålder ----------
  // Byggs av skriptet själv (med inbyggd stil) om sidan inte redan har ett element med id="cat-head".
  // Bilden hämtas från CONFIG.catImageUrl (lägg filen cat_max.jpg bredvid sidan, eller ändra sökvägen).
  let headerBuilt = false;

  function baselineOf(el) {
    const cs = getComputedStyle(el), c = document.createElement('canvas').getContext('2d');
    c.font = `${cs.fontWeight} ${cs.fontSize} ${cs.fontFamily}`;
    const mt = c.measureText('H');
    const lh = cs.lineHeight === 'normal' ? parseFloat(cs.fontSize) * 1.2 : parseFloat(cs.lineHeight);
    return el.getBoundingClientRect().top + (lh - (mt.fontBoundingBoxAscent + mt.fontBoundingBoxDescent)) / 2 + mt.fontBoundingBoxAscent;
  }

  // Skalar MAX till samma bredd som CAT OBSERVER och sänker Statistics så att rubrikens baslinje hamnar i höjd med CAT OBSERVER
  function fitHeader() {
    if (!headerBuilt) return;
    const $ = id => document.getElementById(id);
    const e = $('cat-eyebrow'), m = $('cat-name'), sec = $('cat-stats-col'), h = $('cat-stats-h'), head = $('cat-head');
    if (!(e && m && sec && h && head)) return;
    // MAX får sin storlek från titeln vid referensstorleken 21px (oförändrad storlek). Därefter förminskas titeln
    // så att Cat ObServer och MAX blir exakt lika breda (linjerar i höger- och vänsterkant).
    e.style.fontSize = '21px';
    m.style.fontSize = '100px';
    m.style.fontSize = (100 * (2 / 3) * 0.96 * e.getBoundingClientRect().width / m.getBoundingClientRect().width) + 'px';
    e.style.fontSize = (21 * m.getBoundingClientRect().width / e.getBoundingClientRect().width) + 'px';
    sec.style.marginTop = '0px';
    if (sec.getBoundingClientRect().left >= head.getBoundingClientRect().right - 1)
      sec.style.marginTop = Math.max(0, baselineOf(e) - baselineOf(h)) + 'px';
  }

  // Mobil: rubrik + statistik får hela bredden (ingen 2,5 cm-marginal) och tätare avstånd
  function applyHeaderLayout() {
    const w = document.getElementById('cat-wrap');
    if (!w) return;
    w.style.width = isMobile() ? '100%' : 'calc(100% - 2.5cm)';
    w.style.gap = isMobile() ? '16px' : '40px';
  }

  // Versionsnumret visas längst upp till höger på sidan, i samma svaga grå som texten "Updated ..." (opacity .6)
  function renderVersionTag() {
    if (!CONFIG.showVersion) return;
    let el = document.getElementById('cat-version');
    if (!el) {
      el = document.createElement('div');
      el.id = 'cat-version';
      el.style.cssText = 'position:absolute;top:10px;right:16px;z-index:5;font-size:12px;opacity:.6;';
      document.body.appendChild(el);
    }
    el.textContent = VERSION;
    // Högerkanten på texten placeras 2/3 in på böjen i statusrutans övre högra hörn, sett från vänster: böjen börjar
    // en hörnradie (r) innanför rutans högerkant, så punkten ligger r/3 innanför kanten.
    const stats = document.getElementById(CONFIG.statsContainerId);
    const card = stats && stats.firstElementChild;
    const radius = card ? parseFloat(getComputedStyle(card).borderTopRightRadius) || 0 : 0;
    const right = stats ? document.documentElement.clientWidth - stats.getBoundingClientRect().right : 16;
    el.style.right = Math.max(0, Math.round((right + radius / 3) * 10) / 10) + 'px';
  }

  function buildHeader() {
    if (headerBuilt || document.getElementById('cat-head')) return;
    const stats = document.getElementById(CONFIG.statsContainerId);
    if (!stats || !stats.parentNode) return;
    const prev = stats.previousElementSibling;
    const oldHeading = prev && /^H[1-6]$/.test(prev.tagName) && /statistics/i.test(prev.textContent) ? prev : null;

    const wrap = document.createElement('div');
    wrap.id = 'cat-wrap';
    wrap.style.cssText = 'display:flex;flex-wrap:wrap;gap:40px;align-items:flex-start;justify-content:center;width:calc(100% - 2.5cm);margin:0 auto;';
    const head = document.createElement('header');
    head.id = 'cat-head';
    head.style.cssText = 'display:flex;flex-direction:column;align-items:center;text-align:center;gap:10px;min-width:260px;width:max-content;flex:none;';
    head.innerHTML =
      '<div><div id="cat-eyebrow" style="font-weight:700;display:inline-block;font-size:21px;letter-spacing:.08em;margin-right:-.08em;color:#666666;">Cat ObServer</div><br>' +
      '<div id="cat-name" style="display:inline-block;font-size:34px;font-weight:700;margin:0;line-height:1.15;color:#666666;">MAX</div></div>' +
      `<img src="${CONFIG.catImageUrl}" alt="Max, a tabby cat" style="display:block;margin:0 auto;width:200px;height:auto;border-radius:14px;background:#fff;flex:none;">` +
      `<div id="${CONFIG.ageElementId}" style="white-space:nowrap;align-self:center;width:100%;text-align:center;position:relative;left:-5px;font-size:10.5px;letter-spacing:.08em;text-transform:uppercase;opacity:.65;"></div>`;

    const sec = document.createElement('section');
    sec.id = 'cat-stats-col';
    sec.style.cssText = 'flex:1 1 440px;min-width:0;';
    const h = oldHeading || document.createElement('h2');
    h.id = 'cat-stats-h';
    h.textContent = 'Statistics';
    h.style.cssText = 'font-size:17px;font-weight:700;margin:0 0 10px;line-height:1.2;color:#666666;text-align:left;padding-left:0.3cm;';

    stats.parentNode.insertBefore(wrap, oldHeading || stats);
    sec.appendChild(h);
    sec.appendChild(stats);
    wrap.appendChild(head);
    wrap.appendChild(sec);
    headerBuilt = true;
    window.addEventListener('resize', fitHeader);
    const img = head.querySelector('img');
    img.addEventListener('load', fitHeader);
    if (document.fonts && document.fonts.ready) document.fonts.ready.then(fitHeader);
  }

  function renderAge(nowMs) {
    const el = document.getElementById(CONFIG.ageElementId);
    if (!el) return;
    const n = shifted(nowMs);
    const [by, bm, bd] = CONFIG.birthDate;
    let y = n.getUTCFullYear() - by;
    let m = n.getUTCMonth() + 1 - bm;
    let d = n.getUTCDate() - bd;
    if (d < 0) { m--; d += new Date(Date.UTC(n.getUTCFullYear(), n.getUTCMonth(), 0)).getUTCDate(); }  // dagar i föregående månad
    if (m < 0) { y--; m += 12; }
    const u = (v, word) => `${v} ${word}${v === 1 ? '' : 's'}`;
    el.textContent = `${u(y, 'year')}, ${u(m, 'month')}, ${u(d, 'day')}`;
  }

  // ---------- Trendlinjer: tid utomhus och inomhus över tid (ett gemensamt diagram) ----------
  // Per hel dag (första och sista, ofullständiga dygnen utelämnas): ett 7-dagars glidande medelvärde och en
  // linjär trendlinje (minsta kvadrat) över hela perioden, för både utomhus och inomhus. Sektionen skapas av skriptet
  // om sidan saknar canvas-elementet.
  let trendChart = null;
  const TRENDS = [
    { key: 'outside', name: 'Outside', color: () => CONFIG.colors.outside },
    { key: 'inside', name: 'Inside', color: () => CONFIG.colors.inside },
  ];

  function buildTrend(events, nowMs, key) {
    const valid = events.filter(e => e.state !== 'UNKNOWN');
    if (!valid.length) return null;
    const first = dayStart(valid[0].ts) + DAY;                       // första hela dygnet
    const todayStart = dayStart(nowMs);
    const labels = [], daily = [];
    for (let from = first; from < todayStart; from += DAY) {
      labels.push(fmtDM(from));
      daily.push(Math.round(timeInStates(valid, from, from + DAY)[key] / 3.6e5) / 10);
    }
    const n = daily.length;
    if (n < 2) return null;
    const avg = daily.map((_, i) => {
      if (i < 6) return null;
      let s = 0; for (let k = i - 6; k <= i; k++) s += daily[k];
      return Math.round(s / 7 * 10) / 10;
    });
    // linjär regression y = a + b*x
    let sx = 0, sy = 0, sxx = 0, sxy = 0;
    daily.forEach((y, x) => { sx += x; sy += y; sxx += x * x; sxy += x * y; });
    const b = (n * sxy - sx * sy) / (n * sxx - sx * sx || 1), a = (sy - b * sx) / n;
    const trend = daily.map((_, x) => Math.round((a + b * x) * 10) / 10);
    return { labels, daily, avg, trend, perWeek: b * 7, days: n };
  }

  // Y-axelns steg: 2 timmar. Max: närmaste jämna tal över högsta värdet (minst 8, högst 24)
  const TREND_STEP = 2;
  const trendMax = ds => Math.min(24, Math.max(8, Math.ceil((Math.max(...ds.flatMap(d => [...d.avg.filter(v => v !== null), ...d.trend])) + 0.5) / TREND_STEP) * TREND_STEP));

  function ensureTrendBox() {
    let canvas = document.getElementById(CONFIG.trendCanvasId);
    if (canvas) return canvas;
    const base = document.getElementById(CONFIG.chartCanvasId);
    const anchor = base && (base.closest('.card') || base.parentElement.parentElement);
    if (!anchor || !anchor.parentNode) return null;
    const h = document.createElement('h2');
    h.textContent = 'Time Outside and Inside Over Time';
    const card = document.createElement('div');
    card.className = 'card';
    const wrap = document.createElement('div');
    wrap.style.cssText = 'position:relative;height:300px;';
    canvas = document.createElement('canvas');
    canvas.id = CONFIG.trendCanvasId;
    canvas.setAttribute('role', 'img');
    canvas.setAttribute('aria-label', 'Hours outside and inside per day over time: 7-day averages and linear trends');
    wrap.appendChild(canvas);
    card.appendChild(wrap);
    anchor.parentNode.insertBefore(card, anchor.nextSibling);
    anchor.parentNode.insertBefore(h, card);
    return canvas;
  }

  function renderTrend(events, nowMs) {
    if (!CONFIG.trendEnabled || typeof Chart === 'undefined') return;
    const canvas = ensureTrendBox();
    if (!canvas) return;
    const ds = TRENDS.map(T => buildTrend(events, nowMs, T.key));
    const card = canvas.parentElement.parentElement;
    let cap = card.querySelector('[data-cat-trend-cap]');
    if (!cap) {
      cap = document.createElement('div');
      cap.dataset.catTrendCap = '1';
      cap.style.cssText = `font-size:12px;color:${CONFIG.inkSecondary};margin-top:8px;`;
      card.appendChild(cap);
    }
    if (ds.some(d => !d)) { cap.textContent = 'Not enough data yet (needs at least two full days).'; return; }
    const fw = d => `${d.perWeek >= 0 ? '+' : '−'}${Math.abs(d.perWeek).toFixed(1)} h per week`;
    cap.textContent = `Linear trend over ${ds[0].days} days: outside ${fw(ds[0])}, inside ${fw(ds[1])}.`;
    setWrapHeight(canvas, 260);
    const ym = trendMax(ds);
    if (trendChart) {
      trendChart.data.labels = ds[0].labels;
      ds.forEach((d, i) => { trendChart.data.datasets[2 * i].data = d.avg; trendChart.data.datasets[2 * i + 1].data = d.trend; });
      trendChart.options.scales.y.max = ym;
      trendChart.options.scales.y.ticks.stepSize = TREND_STEP;
      trendChart.update('none');
      return;
    }
    const tick = { color: CONFIG.inkSecondary, font: { size: 11 } };
    const datasets = [];
    TRENDS.forEach((T, i) => {
      const col = T.color();
      datasets.push({ label: `${T.name}, 7-day average`, data: ds[i].avg, borderColor: col, backgroundColor: col, borderWidth: 3, pointRadius: 0, pointHoverRadius: 4, tension: 0.1 });
      datasets.push({ label: `${T.name}, linear trend`, data: ds[i].trend, borderColor: col, backgroundColor: col, borderWidth: 2, borderDash: [6, 5], pointRadius: 0, pointHoverRadius: 0 });
    });
    trendChart = new Chart(canvas, {
      type: 'line',
      data: { labels: ds[0].labels, datasets },
      options: {
        responsive: true,
        maintainAspectRatio: false,
        interaction: { mode: 'index', intersect: false },
        layout: { padding: { top: 8, right: 8 } },
        plugins: { legend: { display: false } },
        scales: {
          x: { grid: { display: true, color: CONFIG.gridColor }, ticks: { ...tick, maxRotation: 0, autoSkip: true, maxTicksLimit: isMobile() ? 5 : 10 } },   // svaga hjälplinjer i y-led vid datumen
          y: {
            min: 0, max: ym, ticks: { ...tick, stepSize: TREND_STEP }, grid: { color: CONFIG.gridColor },
            title: { display: true, text: 'hours', color: CONFIG.inkSecondary, font: { size: 11 } },
          },
        },
      },
    });
    buildLegend(canvas, datasets.map(d => ({ label: d.label, color: d.borderColor })), (i, on) => {
      trendChart.setDatasetVisibility(i, on);
      trendChart.update();
    });
  }

  // ---------- Väder (weather-widget.js) ----------
  // Vädret hämtas med WeatherWidget.load() och ritas så att varje dag får sin väderruta exakt i linje med dagens staplar:
  // skrivbord = en rad per mätvärde direkt under stapeldiagrammet, mobil = en kolumn till höger om de liggande staplarna.
  // Stilen följer diagrammet: samma typsnitt, gråtoner och vågräta linjer. Blått och orange används inte här, eftersom
  // de betyder ute och inne i diagrammet.
  const WX_COL = 104;                                  // mobil: bredd (px) på väderkolumnen
  let weatherDays = null, weatherLoading = false, weatherLast = 0, weatherVer = 0, wxKey = '', weekDates = [];

  function wxStyle() {
    if (document.getElementById('cat-wx-style')) return;
    const st = document.createElement('style');
    st.id = 'cat-wx-style';
    st.textContent =
      // .ww.cw går före färgerna i weather-widget.js, även i mörkt läge (sidan är alltid ljus)
      `.ww.cw{--ww-card:#f6f6f4;--ww-text:${CONFIG.inkPrimary};--ww-muted:${CONFIG.inkSecondary};--ww-accent:${CONFIG.inkSecondary};--ww-snow:${CONFIG.inkSecondary};--ww-sun:#BA7517;` +
      `font-family:helvetica,arial,sans-serif;font-size:11px;line-height:1.3;color:${CONFIG.inkSecondary}}` +
      '.cw b{font-weight:700;color:var(--ww-text)}.cw-nw{white-space:nowrap}' +
      '.cw-strip{position:relative;margin-top:6px}.cw-row{display:flex}' +
      `.cw-day{position:absolute;bottom:0;width:1px;background:${CONFIG.gridColor};pointer-events:none}` +
      '.cw-gut{flex:none;display:flex;align-items:center;white-space:nowrap}' +
      `.cw-cells{display:flex;flex:none;border-top:1px solid ${CONFIG.gridColor}}` +
      `.cw-row:last-of-type .cw-cells{border-bottom:1px solid ${CONFIG.gridColor}}` +
      '.cw-cell{flex:1 1 0;min-width:0;box-sizing:border-box;padding:6px 2px;display:flex;flex-direction:column;align-items:center;justify-content:center;text-align:center}' +
      '.cw .ww-ic{font-size:24px;width:34px;height:28px}' +
      '.cw-temp b{font-size:13px}' +
      `.cw-rain{justify-content:flex-end;height:44px;padding-bottom:0}.cw-dash{margin:auto 0}.cw-bar{box-sizing:border-box;border:1.5px solid ${CONFIG.inkSecondary}}` +
      '.cw-rain .cw-bar{width:22px;margin-top:2px;border-bottom:0;border-radius:4px 4px 0 0}' +
      '.cw-ar{font-size:13px;line-height:1;display:inline-block;vertical-align:-2px;margin-right:2px}' +
      '.cw-cap{margin-top:8px}' +
      '.cw-head{position:absolute;text-align:center;font-size:11px;line-height:14px;font-weight:400}' +
      `.cw-mob{position:absolute;display:flex;align-items:center;gap:4px;box-sizing:border-box;padding:0 2px;border-top:1px solid ${CONFIG.gridColor}}` +
      `.cw-mob:last-child{border-bottom:1px solid ${CONFIG.gridColor}}` +
      '.cw-mob .ww-ic{font-size:22px;width:26px;height:26px;flex:none}.cw-mob b{font-size:12px}' +
      '.cw-mob .cw-bar{display:inline-block;height:8px;margin-left:4px;border-radius:0 2px 2px 0}';
    document.head.appendChild(st);
  }

  const wxNum = v => Number.isFinite(v) ? window.WeatherWidget.fmt(v) : '–';
  const wxIcon = r => `<span class="ww-ic" title="${r.text}">${window.WeatherWidget.icons[r.icon]}</span>`;
  const wxWind = r => `<span class="cw-nw" title="Wind from ${r.dirName}, gusts ${wxNum(r.gust)} m/s">` +
    `<span class="cw-ar" style="transform:rotate(${Math.round((r.dir + 180) % 360)}deg)"><i class="ti ti-arrow-up" aria-hidden="true"></i></span>${wxNum(r.wind)}`;
  // Regnstaplarnas längd (px): gemensam skala för veckan, minst 5 mm så att små mängder inte ser stora ut
  // Regnstaplarna är tomma med grå kantlinje (så att de inte liknar excursions); minst min px så att tomrummet syns
  const rainPx = (mm, days, full, min) => Math.max(min, Math.round(mm / Math.max(5, ...days.map(d => d.prec || 0)) * full));

  // Skrivbord: en rad per mätvärde. html(r): r = dagens väder (saknas om SMHI inte har data)
  const wxRows = days => [
    { name: 'Weather', html: r => r ? wxIcon(r) + `<span>${r.text}</span>` : '–' },
    { name: 'Temp °C', cls: 'cw-temp', html: r => r
      ? `<span title="Highest / lowest"><b class="cw-nw">${wxNum(r.tmax)}</b> / <span class="cw-nw">${wxNum(r.tmin)}</span></span>` : '–' },
    { name: 'Rain mm', cls: 'cw-rain', html: r => r && r.prec > 0
      ? `<b>${wxNum(r.prec)}</b><span class="cw-bar" style="height:${rainPx(r.prec, days, 22, 4)}px"></span>` : '<span class="cw-dash">–</span>' },
    { name: 'Wind m/s', html: r => r ? wxWind(r) + '</span>' : '–' },
  ];

  // Mobil: en kompakt ruta per dag
  function wxCellMobile(r, days) {
    if (!r) return '';
    return wxIcon(r) + `<div><div class="cw-nw"><b>${wxNum(r.tmax)}°</b> ${wxNum(r.tmin)}°</div><div>${wxWind(r)} m/s</span></div>` +
      `<div class="cw-nw">${r.prec > 0 ? `${wxNum(r.prec)} mm<span class="cw-bar" style="width:${rainPx(r.prec, days, 14, 5)}px"></span>` : '0 mm'}</div></div>`;
  }

  // Placerar vädret under/bredvid stapeldiagrammet utifrån diagrammets egen rityta (chartArea). Körs efter varje layout.
  function layoutWeather(c) {
    if (!c || !c.chartArea || !window.WeatherWidget) return;
    const canvas = c.canvas, wrap = canvas.parentElement, ca = c.chartArea, mob = isMobile();
    const key = [mob, weatherVer, Math.round(ca.left), Math.round(ca.right), Math.round(ca.top), Math.round(ca.bottom), Math.round(c.width)].join();
    if (key === wxKey) return;
    wxKey = key;
    document.querySelectorAll('[data-cat-wx]').forEach(n => n.remove());
    if (!weatherDays) return;
    wxStyle();
    const byDate = {};
    weatherDays.forEach(d => { byDate[d.date] = d; });
    const mk = (tag, cls) => { const e = document.createElement(tag); e.className = cls; e.dataset.catWx = '1'; return e; };
    let last = wrap;
    if (!mob) {
      const strip = mk('div', 'ww cw cw-strip');
      const gutW = canvas.offsetLeft + ca.left, cellsW = ca.right - ca.left;
      strip.innerHTML = wxRows(weatherDays).map(row =>
        `<div class="cw-row"><div class="cw-gut" style="width:${gutW}px">${row.name}</div>` +
        `<div class="cw-cells" style="width:${cellsW}px">` +
        weekDates.map(d => `<div class="cw-cell ${row.cls || ''}">${row.html(byDate[d])}</div>`).join('') + '</div></div>').join('') +
        // lodräta linjer mellan dagarna, från diagrammets nederkant och förbi datumen: visar vilka staplar vädret hör till (6 = .cw-strip margin-top)
        Array.from({ length: weekDates.length + 1 }, (_, i) =>
          `<span class="cw-day" style="left:${(gutW + cellsW * i / weekDates.length - 0.5).toFixed(1)}px;top:${-(c.height - ca.bottom + 6).toFixed(1)}px"></span>`).join('');
      wrap.parentElement.insertBefore(strip, wrap.nextSibling);
      last = strip;
    } else {
      const rowH = (ca.bottom - ca.top) / weekDates.length;
      const ov = mk('div', 'ww cw');
      ov.style.cssText = 'position:absolute;left:0;top:0;width:100%;height:0;';
      const head = document.createElement('div');                    // rubrik centrerad ovanför kolumnen, i höjd med axelrubriken "excursions"
      head.className = 'cw-head';
      head.style.cssText = `left:${c.width - WX_COL}px;top:${c.scales.x1.top + 2}px;width:${WX_COL}px;`;   // + 2 px: samma baslinje som axelrubriken
      head.style.fontFamily = Chart.defaults.font.family;           // samma typsnitt som axelrubriken "excursions"
      head.textContent = 'Weather';
      ov.appendChild(head);
      weekDates.forEach((d, i) => {
        const cell = document.createElement('div');
        cell.className = 'cw-mob';
        cell.style.cssText = `left:${c.width - WX_COL}px;top:${ca.top + i * rowH}px;width:${WX_COL}px;height:${rowH + (i === weekDates.length - 1 ? 1 : 0)}px;`;   // + 1 px: plats för strecket under sista dagen
        cell.innerHTML = wxCellMobile(byDate[d], weatherDays);
        ov.appendChild(cell);
      });
      wrap.appendChild(ov);
    }
    const cap = mk('div', 'ww cw cw-cap');
    cap.textContent = 'SMHI observations, station Gothenburg (today so far).';
    last.parentElement.insertBefore(cap, last.nextSibling);
  }
  const wxPlugin = { id: 'wxLayout', afterLayout: c => layoutWeather(c) };

  function loadWeatherScript(cb) {
    if (window.WeatherWidget) return cb();
    const s = document.createElement('script');
    s.src = CONFIG.weatherScriptUrl;
    s.onload = cb;
    s.onerror = () => { weatherLoading = false; };
    document.head.appendChild(s);
  }

  function renderWeather() {
    if (!CONFIG.weatherEnabled || weatherLoading) return;
    if (Date.now() - weatherLast < CONFIG.weatherRefreshMs) return;   // vädret ändras långsamt: uppdatera sällan
    weatherLast = Date.now() - CONFIG.weatherRefreshMs + 5 * 60 * 1000;   // vid fel: försök igen om 5 min
    weatherLoading = true;
    loadWeatherScript(() => {
      window.WeatherWidget.load({ days: 7, includeToday: true, timeZone: 'Europe/Stockholm' })
        .then(days => {
          if (!days || !days.length) return;
          weatherDays = days; weatherLast = Date.now(); weatherVer++;
          if (chart) {
            if (isMobile()) chart.options.layout.padding.right = 26 + WX_COL;
            chart.update();
          }
        })
        .catch(() => {})
        .finally(() => { weatherLoading = false; });
    });
  }

  // ---------- Tidslinje: senaste 7 dygnen (före veckodiagrammet) ----------
  // En rad per dygn (idag överst), 00–24. Färgerna är desamma som i resten av sidan: inne = CONFIG.colors.inside,
  // ute = CONFIG.colors.outside. Randigt = ingen data (före första observationen). Håll muspekaren över en del för tider.
  // Strecket under varje rad visar dagsljuset: från soluppgång till solnedgång, på samma klockslagsaxel.
  let timelineHtml = '';

  // Soluppgång/solnedgång (NOAA-förenklad algoritm) för Göteborg, visas i fast UTC+1 som resten av sidan.
  const SUN = { lat: 57.7089, lon: 11.9746 };
  function sunTimes(dateStr) {
    const [Y, M, D] = dateStr.split('-').map(Number);
    const rad = Math.PI / 180;
    const n = Math.round((Date.UTC(Y, M - 1, D, 12) - Date.UTC(2000, 0, 1, 12)) / 864e5);
    const Jstar = n - SUN.lon / 360;
    const Mn = (357.5291 + 0.98560028 * Jstar) % 360;
    const C = 1.9148 * Math.sin(Mn * rad) + 0.02 * Math.sin(2 * Mn * rad) + 0.0003 * Math.sin(3 * Mn * rad);
    const lam = (Mn + C + 180 + 102.9372) % 360;
    const Jt = Jstar + 0.0053 * Math.sin(Mn * rad) - 0.0069 * Math.sin(2 * lam * rad);
    const dec = Math.asin(Math.sin(lam * rad) * Math.sin(23.4397 * rad));
    const cosH = (Math.sin(-0.833 * rad) - Math.sin(SUN.lat * rad) * Math.sin(dec)) / (Math.cos(SUN.lat * rad) * Math.cos(dec));
    if (cosH > 1 || cosH < -1) return null;
    const H = Math.acos(cosH) / rad;
    const hhmm = j => {
      const m = ((Math.round((j - n) * 1440 + 720 + 60) % 1440) + 1440) % 1440;   // UTC+1
      return String(Math.floor(m / 60)).padStart(2, '0') + ':' + String(m % 60).padStart(2, '0');
    };
    return { rise: hhmm(Jt - H / 360), set: hhmm(Jt + H / 360) };
  }

  // Delar upp [from, to) i perioder med samma läge. Läget bärs över från senaste händelsen före from.
  function daySegments(valid, from, to) {
    const segs = [];
    let state = 'UNKNOWN', i = 0, t = from;
    while (i < valid.length && valid[i].ts <= from) { state = valid[i].state; i++; }
    for (; i < valid.length && valid[i].ts < to; i++) {
      if (valid[i].ts > t) segs.push({ a: t, b: valid[i].ts, state });
      t = valid[i].ts; state = valid[i].state;
    }
    if (to > t) segs.push({ a: t, b: to, state });
    return segs.reduce((m, s) => {                                   // slå ihop t.ex. två EXIT i rad till en period
      const p = m[m.length - 1];
      if (p && p.state === s.state && p.b === s.a) p.b = s.b; else m.push({ ...s });
      return m;
    }, []);
  }

  function ensureTimelineBox() {
    let box = document.getElementById('cat-timeline');
    if (box) return box;
    const base = document.getElementById(CONFIG.chartCanvasId);
    const anchor = base && (base.closest('.card') || base.parentElement.parentElement);
    if (!anchor || !anchor.parentNode) return null;
    const h = document.createElement('h2');
    h.textContent = 'Timeline – Last Seven Days';
    const card = document.createElement('div');
    card.className = 'card';
    box = document.createElement('div');
    box.id = 'cat-timeline';
    card.appendChild(box);
    // Placeras före veckodiagrammet (före dess rubrik, om den finns)
    const prev = anchor.previousElementSibling;
    const before = prev && /^H[1-6]$/.test(prev.tagName) ? prev : anchor;
    anchor.parentNode.insertBefore(h, before);
    anchor.parentNode.insertBefore(card, before);
    return box;
  }

  function renderTimeline(events, nowMs) {
    if (!CONFIG.timelineEnabled) return;
    const box = ensureTimelineBox();
    if (!box) return;
    const valid = events.filter(e => e.state !== 'UNKNOWN');
    const mob = isMobile();
    const todayStart = dayStart(nowMs);
    const col = { INSIDE: CONFIG.colors.inside, OUTSIDE: CONFIG.colors.outside, UNKNOWN: CONFIG.colors.noData };
    const name = { INSIDE: 'Inside', OUTSIDE: 'Outside', UNKNOWN: 'No data' };
    const pct = ms => (ms / DAY * 100).toFixed(2) + '%';
    const labelW = mob ? 64 : 84, totW = mob ? 62 : 96, fs = mob ? 11 : 13, gap = mob ? 8 : 12;
    const grid = [6, 12, 18].map(h =>
      `<div style="position:absolute;top:0;bottom:0;left:${h / 24 * 100}%;width:1px;background:rgba(255,255,255,0.6);"></div>`).join('');

    const dayPct = hhmm => { const [h, m] = hhmm.split(':').map(Number); return (h * 60 + m) / 1440 * 100; };
    const sunOf = from => sunTimes(shifted(from).toISOString().slice(0, 10));
    const sunBar = from => {
      const t = sunOf(from);
      return t ? `<div title="Daylight ${t.rise}–${t.set}" style="position:absolute;top:calc(100% + 3px);height:4px;border-radius:2px;` +
        `left:${dayPct(t.rise).toFixed(2)}%;width:${(dayPct(t.set) - dayPct(t.rise)).toFixed(2)}%;background:${CONFIG.colors.daylight};"></div>` : '';
    };

    let rows = '';
    for (let d = 0; d < 7; d++) {
      const from = todayStart - d * DAY;
      const to = Math.min(from + DAY, nowMs);                        // idag: fram till nu, resten är tomt
      const segs = daySegments(valid, from, to);
      const out = segs.reduce((a, s) => a + (s.state === 'OUTSIDE' ? s.b - s.a : 0), 0);
      const bars = segs.map(s => {
        const end = s.b >= from + DAY ? '24:00' : fmtHMclock(s.b);
        return `<div title="${name[s.state]} ${fmtHMclock(s.a)}–${end} (${fmtHM(s.b - s.a)})" ` +
          `style="position:absolute;top:0;bottom:0;left:${pct(s.a - from)};width:${pct(s.b - s.a)};background:${col[s.state]};"></div>`;
      }).join('');
      rows += `<div style="display:flex;align-items:center;gap:${gap}px;">` +
        `<div style="width:${labelW}px;flex:none;font-size:${fs}px;white-space:nowrap;${d === 0 ? 'font-weight:700;' : ''}">${WEEKDAYS[shifted(from).getUTCDay()]} ${fmtDM(from)}</div>` +
        `<div style="position:relative;flex:1;min-width:0;"><div style="position:relative;height:${mob ? 20 : 24}px;border-radius:5px;overflow:hidden;background:${CONFIG.colors.future};">${bars}${grid}</div>${sunBar(from)}</div>` +
        `<div style="width:${totW}px;flex:none;text-align:right;font-size:${fs}px;white-space:nowrap;">${fmtHM(out)}</div></div>`;
    }

    // Ett streck per timme (längre vid siffrorna). Siffror var tredje timme.
    const labelStep = 3;
    const hourMarks = Array.from({ length: 25 }, (_, h) =>
      `<span style="position:absolute;top:0;left:${(h / 24 * 100).toFixed(3)}%;width:1px;height:${h % labelStep ? 5 : 8}px;` +
      `transform:translateX(${h === 0 ? '0' : h === 24 ? '-100%' : '-50%'});background:#a0a0a0;"></span>`).join('');
    const hourLabels = Array.from({ length: 24 / labelStep + 1 }, (_, i) => i * labelStep).map(h =>
      `<span style="position:absolute;top:10px;left:${h / 24 * 100}%;transform:translateX(${h === 0 ? '0' : h === 24 ? '-100%' : '-50%'});">${pad(h)}</span>`).join('');
    const ticks = `<div style="display:flex;gap:${gap}px;font-size:11px;color:${CONFIG.inkSecondary};">` +
      `<div style="width:${labelW}px;flex:none;"></div><div style="position:relative;flex:1;height:24px;">${hourMarks}${hourLabels}</div>` +
      `<div style="width:${totW}px;flex:none;text-align:right;padding-top:10px;box-sizing:border-box;">time outside</div></div>`;

    const today = sunOf(todayStart);
    const sunLegend = today ? `<span style="display:inline-flex;align-items:center;gap:6px;"><span style="width:14px;height:4px;border-radius:2px;background:${CONFIG.colors.daylight};"></span>Daylight, today ${today.rise}–${today.set}</span>` : '';
    const sw = (bg, label) => `<span style="display:inline-flex;align-items:center;gap:6px;"><span style="width:14px;height:10px;border-radius:2px;background:${bg};"></span>${label}</span>`;
    const legend = `<div style="display:flex;flex-wrap:wrap;gap:${mob ? '6px 14px' : '16px'};margin-bottom:${CONFIG.legendGap}px;font-size:12px;color:${CONFIG.inkSecondary};">` +
      sw(CONFIG.colors.outside, 'Outside') + sw(CONFIG.colors.inside, 'Inside') + sw(CONFIG.colors.noData, 'No data') + sunLegend + `</div>`;

    const html = legend + `<div style="display:flex;flex-direction:column;gap:${mob ? 12 : 14}px;">${rows}${ticks}</div>`;
    if (html !== timelineHtml) { box.innerHTML = html; timelineHtml = html; }   // ritas bara om när något ändrats
  }

  // ---------- Schemaläggare ----------
  // En enda timer driver alla återkommande uppgifter, var och en i sin egen takt. Uppgifter med align: true körs
  // på jämna gränser (t.ex. varje minutskifte), så att klockor och minuttider byter samtidigt som den riktiga klockan.
  // När fliken är dold körs ingenting alls; när den syns igen körs alla uppgifter direkt.
  // index.php lägger till sina egna uppgifter (hämtning av observationer, klockan) med CatStats.schedule().
  const tasks = [];
  let timer = null, started = false;

  function schedule(name, everyMs, fn, opts) {
    tasks.push({ name, every: everyMs, fn, align: !!(opts && opts.align), next: 0 });
    if (started) runDue();
  }

  function runDue() {
    clearTimeout(timer);
    timer = null;
    if (document.visibilityState === 'hidden' || !tasks.length) return;   // startas om av visibilitychange
    const now = Date.now();
    tasks.forEach(t => {
      if (now < t.next) return;
      t.next = t.align ? (Math.floor(now / t.every) + 1) * t.every : now + t.every;
      try { t.fn(); } catch (e) { console.error(`CatStats: task "${t.name}" failed`, e); }
    });
    const due = Math.min(...tasks.map(t => t.next));
    timer = setTimeout(runDue, Math.max(20, due - Date.now() + 5));   // +5 ms: säkert över gränsen
  }

  function runAllNow() {
    tasks.forEach(t => { t.next = 0; });
    runDue();
  }

  // ---------- Uppdateringar ----------
  let events = [];                                                   // observationerna, läses från tabellen bara när datan ändrats
  let trendDay = null;                                               // dygnet trenddiagrammet senast ritades för

  const nowFor = ev => Math.max(Date.now(), ev.length ? ev[ev.length - 1].ts : 0);   // skydd mot klockskillnad

  // Delar som ändras med tiden (allt visas i hela minuter): körs på varje minutskifte
  function renderTimeBased() {
    const nowMs = nowFor(events);
    renderAge(nowMs);
    renderStats(events, nowMs);
    renderPie(events, nowMs);
    renderChart(events, nowMs);                                      // dagens stapel växer med tiden
    renderTimeline(events, nowMs);
    if (dayStart(nowMs) !== trendDay) { trendDay = dayStart(nowMs); renderTrend(events, nowMs); }   // nytt dygn = ny hel dag i trenden
  }

  // Ny eller ändrad data: läs om tabellen och rita om allt som bygger på observationerna
  function dataChanged() {
    events = readEvents();
    const nowMs = nowFor(events);
    trendDay = dayStart(nowMs);
    renderAge(nowMs);
    renderStats(events, nowMs);
    renderPie(events, nowMs);
    renderChart(events, nowMs);
    renderTrend(events, nowMs);
    renderTimeline(events, nowMs);
  }

  // Allt, inklusive layout (vid start, när fönstrets bredd ändras och när fliken visas igen)
  function refresh() {
    buildHeader();
    applyHeaderLayout();
    dataChanged();
    fitHeader();
    renderVersionTag();
    renderWeather();
  }

  const VERSION = 'v6.20';
  // Versionsnummer (major.minor): major höjs vid större/ändrade funktioner, minor vid mindre justeringar. Start: v1.0 (2026-12-12).
  // version: används för att kontrollera att webbläsaren har laddat rätt fil (skriv CatStats.version i webbläsarens konsol)
  window.CatStats = {
    refresh, dataChanged, schedule,
    version: `${VERSION} · 2026-12-30 vädret under veckodiagrammet i samma stil som diagrammet; dagsljuset som streck i tidslinjen`,
  };

  document.addEventListener('DOMContentLoaded', () => {
    refresh();
    schedule('sensors', CONFIG.sensorPollMs, loadSensors);
    schedule('time', CONFIG.timeRenderMs, renderTimeBased, { align: true });
    schedule('weather', CONFIG.weatherCheckMs, renderWeather);       // renderWeather hämtar själv bara var 30:e minut
    started = true;
    runDue();

    // Dold flik: allt pausas. Synlig igen: rita om allt och kör alla uppgifter direkt (tiderna kan ha gått långt).
    document.addEventListener('visibilitychange', () => {
      if (document.visibilityState === 'hidden') { clearTimeout(timer); timer = null; return; }
      refresh();
      runAllNow();
    });

    // Rita om när fönstrets bredd ändras (t.ex. vrida mobilen eller ändra fönsterstorlek)
    let lastW = window.innerWidth, resizeTimer = null;
    window.addEventListener('resize', () => {
      clearTimeout(resizeTimer);
      resizeTimer = setTimeout(() => { if (window.innerWidth !== lastW) { lastW = window.innerWidth; refresh(); } }, 150);
    });
  });
})();
