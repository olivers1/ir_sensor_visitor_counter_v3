/**
 * weather-widget.js
 * Past-7-days weather for Gothenburg (Sjömansgatan area), rendered as day columns.
 *
 * Data: SMHI open data (the same station Göteborg that yr.no shows observations from).
 *   - Göteborg (71420): temperature, wind speed, wind direction, gusts, precipitation
 *   - Göteborg Sol (71415): sunshine duration  -> sunny / partly cloudy / cloudy
 *   - Göteborg-Landvetter (71380): present weather code -> rain / sleet / snow
 *
 * Usage:
 *   <div id="weather"></div>
 *   <script src="weather-widget.js"></script>
 *   <script>WeatherWidget.render(document.getElementById('weather'));</script>
 *
 * Options (all optional):
 *   WeatherWidget.render(el, { days: 7, timeZone: 'Europe/Stockholm' });
 *   includeToday: true also includes today's (partial) observations.
 *
 * WeatherWidget.load(options) returns a Promise of the day objects without drawing anything (used by cat_stats.js).
 *
 * Needs a browser with fetch() and an internet connection. Icons come from the
 * Tabler Icons webfont, which the script loads from cdn.jsdelivr.net if missing.
 */
(function (global) {
  'use strict';

  var API = 'https://opendata-download-metobs.smhi.se/api/version/1.0/parameter/';
  var STATIONS = { main: 71420, sun: 71415, wx: 71380 };
  var PARAMS = {
    temp:  { p: 1,  s: STATIONS.main },
    wdir:  { p: 3,  s: STATIONS.main },
    wspd:  { p: 4,  s: STATIONS.main },
    gust:  { p: 21, s: STATIONS.main },
    prec:  { p: 7,  s: STATIONS.main },
    sun:   { p: 10, s: STATIONS.sun },
    code:  { p: 13, s: STATIONS.wx }
  };
  var TABLER_CSS = 'https://cdn.jsdelivr.net/npm/@tabler/icons-webfont@latest/dist/tabler-icons.min.css';

  var COMPASS = ['N', 'NE', 'E', 'SE', 'S', 'SW', 'W', 'NW'];
  var WEEKDAY = ['Sun', 'Mon', 'Tue', 'Wed', 'Thu', 'Fri', 'Sat'];
  var MONTH = ['Jan', 'Feb', 'Mar', 'Apr', 'May', 'Jun', 'Jul', 'Aug', 'Sep', 'Oct', 'Nov', 'Dec'];

  var ICONS = {
    sun:   '<i class="ti ti-sun ww-sun" aria-hidden="true"></i>',
    part:  '<i class="ti ti-sun ww-sun ww-part-sun" aria-hidden="true"></i>' +
           '<i class="ti ti-cloud ww-cloud ww-part-cloud" aria-hidden="true"></i>',
    cloud: '<i class="ti ti-cloud ww-cloud" aria-hidden="true"></i>',
    rain:  '<i class="ti ti-cloud-rain ww-rain" aria-hidden="true"></i>',
    sleet: '<i class="ti ti-cloud-rain ww-rain" aria-hidden="true"></i>' +
           '<i class="ti ti-snowflake ww-snow ww-sleet-flake" aria-hidden="true"></i>',
    snow:  '<i class="ti ti-cloud-snow ww-snow" aria-hidden="true"></i>'
  };
  var LEGEND = { sun: 'Sunny', part: 'Partly cloudy', cloud: 'Cloudy', rain: 'Rain', sleet: 'Sleet', snow: 'Snow' };

  var CSS =
    '.ww{--ww-card:#fff;--ww-border:rgba(0,0,0,.1);--ww-text:#1f1f1f;--ww-muted:#6b6b6b;' +
    '--ww-accent:#185FA5;--ww-accent-bg:#E6F1FB;--ww-neutral-bg:#f1f1f1;--ww-sun:#BA7517;--ww-snow:#378ADD;' +
    'font-family:system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;color:var(--ww-text)}' +
    '@media (prefers-color-scheme:dark){.ww{--ww-card:#1f1f1f;--ww-border:rgba(255,255,255,.12);' +
    '--ww-text:#eee;--ww-muted:#a0a0a0;--ww-accent:#85B7EB;--ww-accent-bg:#0C447C;--ww-neutral-bg:#2a2a2a;--ww-sun:#EF9F27}}' +
    '.ww-grid{display:grid;grid-template-columns:repeat(var(--ww-cols,7),minmax(0,1fr));gap:8px}' +
    '.ww-day{background:var(--ww-card);border:1px solid var(--ww-border);border-radius:12px;padding:12px 6px;' +
    'text-align:center;display:flex;flex-direction:column;align-items:center;gap:6px}' +
    '.ww-dn{font-size:14px;font-weight:600}.ww-dt{font-size:12px;color:var(--ww-muted)}' +
    '.ww-ic{font-size:34px;width:44px;height:40px;display:flex;align-items:center;justify-content:center;position:relative}' +
    '.ww-sun{color:var(--ww-sun)}.ww-cloud{color:var(--ww-muted)}.ww-rain{color:var(--ww-accent)}.ww-snow{color:var(--ww-snow)}' +
    '.ww-part-sun{font-size:.7em;position:absolute;left:0;top:0}.ww-part-cloud{position:relative;left:.2em;top:.15em}' +
    '.ww-sleet-flake{font-size:.5em;position:absolute;right:0;bottom:0;background:var(--ww-card);border-radius:50%}' +
    '.ww-tx{font-size:20px;font-weight:600}.ww-tn{font-size:13px;color:var(--ww-muted)}' +
    '.ww-w{font-size:13px;display:flex;flex-direction:column;align-items:center;gap:2px}' +
    '.ww-ar{font-size:22px;color:var(--ww-accent);display:inline-block}' +
    '.ww-lbl{font-size:11px;color:var(--ww-muted)}' +
    '.ww-p{font-size:13px;border-radius:8px;padding:2px 8px;background:var(--ww-neutral-bg);color:var(--ww-muted)}' +
    '.ww-p.wet{background:var(--ww-accent-bg);color:var(--ww-accent)}' +
    '.ww-lg{display:flex;flex-wrap:wrap;gap:6px 16px;font-size:12px;color:var(--ww-muted);margin-top:12px}' +
    '.ww-lg span{display:flex;align-items:center;gap:6px}.ww-lg .ww-ic{font-size:20px;width:26px;height:22px}' +
    '.ww-src{font-size:11px;color:var(--ww-muted);margin-top:8px}' +
    '@media (max-width:640px){.ww-grid{grid-template-columns:repeat(auto-fit,minmax(90px,1fr))}}';

  // ---------- helpers ----------

  function ensureAssets() {
    if (!document.querySelector('link[href*="tabler-icons"]')) {
      var link = document.createElement('link');
      link.rel = 'stylesheet';
      link.href = TABLER_CSS;
      document.head.appendChild(link);
    }
    if (!document.getElementById('ww-style')) {
      var style = document.createElement('style');
      style.id = 'ww-style';
      style.textContent = CSS;
      document.head.appendChild(style);
    }
  }

  function fetchSeries(param, station) {
    var url = API + param + '/station/' + station + '/period/latest-months/data.json';
    return fetch(url)
      .then(function (r) { return r.ok ? r.json() : null; })
      .then(function (j) {
        if (!j || !j.value) return [];
        return j.value.map(function (v) { return { t: v.date, v: parseFloat(v.value) }; })
          .filter(function (v) { return !isNaN(v.v); });
      })
      .catch(function () { return []; });
  }

  function localParts(t, timeZone) {
    var f = new Intl.DateTimeFormat('en-CA', {
      timeZone: timeZone, year: 'numeric', month: '2-digit', day: '2-digit'
    });
    return f.format(new Date(t)); // YYYY-MM-DD
  }

  function fmt(n) {
    return (Math.round(n * 10) / 10).toFixed(1).replace('-', '−');
  }

  function sum(a) { return a.reduce(function (s, x) { return s + x; }, 0); }
  function mean(a) { return a.length ? sum(a) / a.length : 0; }

  // SMHI "present weather" (WMO WaWa automatic station codes)
  function codeKind(c) {
    if (c === 124 || (c >= 170 && c <= 178) || (c >= 185 && c <= 187)) return 'snow';
    if (c === 167 || c === 168) return 'sleet';
    if (c >= 150 && c <= 158) return 'drizzle';
    if (c >= 180 && c <= 184) return 'showers';
    if (c === 123 || (c >= 160 && c <= 166)) return 'rain';
    return null;
  }

  function kindFromTemp(t) {
    if (t <= 0) return 'snow';
    if (t <= 1.5) return 'sleet';
    return 'rain';
  }

  // ---------- aggregation ----------

  function buildDays(data, opts) {
    var tz = opts.timeZone;
    var today = localParts(Date.now(), tz);
    var byDay = {};

    Object.keys(data).forEach(function (key) {
      data[key].forEach(function (pt) {
        var d = localParts(pt.t, tz);
        if (d >= today && !opts.includeToday) return; // only complete days (unless includeToday)
        var day = byDay[d] || (byDay[d] = {});
        (day[key] || (day[key] = [])).push(pt);
      });
    });

    var keys = Object.keys(byDay).sort().slice(-opts.days);

    return keys.map(function (d) {
      var x = byDay[d];
      var temps = (x.temp || []).map(function (p) { return p.v; });
      var tempAt = {};
      (x.temp || []).forEach(function (p) { tempAt[p.t] = p.v; });
      var codeAt = {};
      (x.code || []).forEach(function (p) { codeAt[p.t] = p.v; });
      var spdAt = {};
      (x.wspd || []).forEach(function (p) { spdAt[p.t] = p.v; });

      // speed-weighted mean wind direction (where the wind comes from)
      var u = 0, v = 0;
      (x.wdir || []).forEach(function (p) {
        var s = spdAt[p.t] || 0, r = p.v * Math.PI / 180;
        u += s * Math.sin(r); v += s * Math.cos(r);
      });
      var dir = (Math.atan2(u, v) * 180 / Math.PI + 360) % 360;

      // precipitation and its type
      var precHours = (x.prec || []).filter(function (p) { return p.v > 0; });
      var prec = sum(precHours.map(function (p) { return p.v; }));
      var counts = { snow: 0, sleet: 0, drizzle: 0, showers: 0, rain: 0 };
      precHours.forEach(function (p) {
        var k = codeKind(codeAt[p.t]);
        if (!k && tempAt[p.t] !== undefined) k = kindFromTemp(tempAt[p.t]);
        if (k) counts[k]++;
      });
      var liquid = counts.drizzle + counts.showers + counts.rain;

      var sunH = sum((x.sun || []).map(function (p) { return p.v; })) / 3600;

      var icon, label;
      if (prec > 0 && (prec >= 0.5 || sunH < 0.5)) {
        if (counts.snow && !liquid && !counts.sleet) { icon = 'snow'; label = 'Snow'; }
        else if (counts.sleet || (counts.snow && liquid)) { icon = 'sleet'; label = 'Sleet'; }
        else {
          icon = 'rain';
          var top = ['showers', 'drizzle', 'rain'].sort(function (a, b) { return counts[b] - counts[a]; })[0];
          label = top === 'showers' ? 'Rain showers' : top === 'drizzle' ? 'Drizzle'
                : prec < 2 ? 'Light rain' : 'Rain';
        }
      } else if (sunH >= 3 && prec === 0) { icon = 'sun'; label = 'Sunny'; }
      else if (sunH >= 0.5) { icon = 'part'; label = 'Partly cloudy'; }
      else { icon = 'cloud'; label = 'Cloudy'; }

      var date = new Date(d + 'T12:00:00Z');
      return {
        date: d,
        weekday: WEEKDAY[date.getUTCDay()],
        label: date.getUTCDate() + ' ' + MONTH[date.getUTCMonth()],
        icon: icon,
        text: label,
        tmax: temps.length ? Math.max.apply(null, temps) : NaN,
        tmin: temps.length ? Math.min.apply(null, temps) : NaN,
        wind: mean((x.wspd || []).map(function (p) { return p.v; })),
        gust: Math.max.apply(null, [0].concat((x.gust || []).map(function (p) { return p.v; }))),
        dir: dir,
        dirName: COMPASS[Math.round(dir / 45) % 8],
        prec: prec
      };
    });
  }

  // ---------- rendering ----------

  function dayHtml(r) {
    var wet = r.prec > 0;
    return '<div class="ww-day">' +
      '<div><div class="ww-dn">' + r.weekday + '</div><div class="ww-dt">' + r.label + '</div></div>' +
      '<div class="ww-ic" title="' + r.text + '">' + ICONS[r.icon] + '</div>' +
      '<div class="ww-dt">' + r.text + '</div>' +
      '<div><div class="ww-tx">' + fmt(r.tmax) + '°</div><div class="ww-tn">' + fmt(r.tmin) + '°</div></div>' +
      '<div class="ww-w">' +
        '<span class="ww-ar" style="transform:rotate(' + Math.round((r.dir + 180) % 360) + 'deg)" ' +
        'aria-label="Wind from ' + r.dirName + '"><i class="ti ti-arrow-up" aria-hidden="true"></i></span>' +
        '<span>' + fmt(r.wind) + ' m/s</span>' +
        '<span class="ww-lbl">' + r.dirName + ' · gusts ' + fmt(r.gust) + '</span>' +
      '</div>' +
      '<span class="ww-p' + (wet ? ' wet' : '') + '">' + fmt(r.prec) + ' mm</span>' +
    '</div>';
  }

  function legendHtml() {
    return '<div class="ww-lg">' + Object.keys(LEGEND).map(function (k) {
      return '<span><span class="ww-ic">' + ICONS[k] + '</span>' + LEGEND[k] + '</span>';
    }).join('') + '</div>';
  }

  // Hämtar och sammanställer dygnen utan att rita något (används av cat_stats.js för att linjera väder med staplarna)
  function load(options) {
    var opts = { days: 7, timeZone: 'Europe/Stockholm' };
    for (var k in options || {}) opts[k] = options[k];
    ensureAssets();
    var keys = Object.keys(PARAMS);
    return Promise.all(keys.map(function (k) { return fetchSeries(PARAMS[k].p, PARAMS[k].s); }))
      .then(function (series) {
        var data = {};
        keys.forEach(function (k, i) { data[k] = series[i]; });
        if (!data.temp.length) throw new Error('no data');
        return buildDays(data, opts);
      });
  }

  function render(container, options) {
    var opts = { days: 7, timeZone: 'Europe/Stockholm' };
    for (var k in options || {}) opts[k] = options[k];

    ensureAssets();
    container.classList.add('ww');
    container.innerHTML = '<div class="ww-dt">Loading weather…</div>';

    var keys = Object.keys(PARAMS);
    return Promise.all(keys.map(function (k) { return fetchSeries(PARAMS[k].p, PARAMS[k].s); }))
      .then(function (series) {
        var data = {};
        keys.forEach(function (k, i) { data[k] = series[i]; });
        if (!data.temp.length) throw new Error('no data');

        var days = buildDays(data, opts);
        container.style.setProperty('--ww-cols', days.length);
        container.innerHTML =
          '<div class="ww-grid">' + days.map(dayHtml).join('') + '</div>' +
          legendHtml() +
          '<div class="ww-src">Observations: SMHI, station Gothenburg. Updated ' +
          new Date().toLocaleString('en-GB', { timeZone: opts.timeZone }) + '.</div>';
        return days;
      })
      .catch(function () {
        container.innerHTML = '<div class="ww-dt">Couldn’t load weather data from SMHI. Try again later.</div>';
        return [];
      });
  }

  global.WeatherWidget = { render: render, load: load, buildDays: buildDays, icons: ICONS, fmt: fmt };
})(window);
