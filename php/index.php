<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Cat ObServer</title>
<link rel="icon" type="image/x-icon" href="favicon.ico?v=<?php echo @filemtime(__DIR__ . '/favicon.ico'); ?>">
<link rel="shortcut icon" href="favicon.ico?v=<?php echo @filemtime(__DIR__ . '/favicon.ico'); ?>">
<link rel="icon" type="image/png" sizes="64x64" href="favicon.png?v=<?php echo @filemtime(__DIR__ . '/favicon.png'); ?>">
<link rel="apple-touch-icon" href="apple-touch-icon.png?v=<?php echo @filemtime(__DIR__ . '/apple-touch-icon.png'); ?>">
<style>
    body {
        font-family: helvetica, arial, sans-serif;
        color: #1a1a1a;
        background: #ffffff;
        margin: 16px;
    }

    /* Whole page centred. The header (cat image, CAT OBSERVER, MAX, age) and the Statistics column are built by cat_stats.js */
    .page {
        max-width: 1080px;
        margin: 0 auto;
    }

    h2 {
        font-size: 17px;
        color: #666666;
        margin: 28px auto 10px;
        width: calc(100% - 2.5cm);
        box-sizing: border-box;
        padding-left: 0.3cm;
        text-align: left;
    }

    /* Card around each chart; cat_stats.js puts the legend (checkboxes) inside it, above the chart */
    .card {
        box-sizing: border-box;
        width: calc(100% - 2.5cm);
        margin: 0 auto;
        background: #f6f6f4;
        border: 1px solid rgba(11, 11, 11, 0.12);
        border-radius: 12px;
        padding: 14px 16px;
    }

    /* Containers for the charts: fixed height and position: relative (required by Chart.js / cat_stats.js) */
    .chart-wrap {
        position: relative;
        height: 340px;
    }

    #current-datetime {
        font-size: 14px;
        margin: 6px 0;
    }

    details {
        width: calc(100% - 2.5cm);
        margin: 0 auto;
    }

    details summary {
        cursor: pointer;
        font-weight: 700;
        font-size: 17px;
        color: #666666;
        margin: 28px 0 10px;
        padding-left: 0.3cm;
    }

    table.observations {
        border-collapse: collapse;
    }

    /* Mobile layout (narrow screens): full width, tighter spacing. cat_stats.js adapts the tables and charts itself. */
    @media (max-width: 640px) {
        body { margin: 10px; }
        h2 { width: 100%; margin-top: 22px; }
        .card { width: 100%; padding: 10px 8px; }
        details { width: 100%; }
        details summary { margin-top: 22px; }
        table.observations { display: block; overflow-x: auto; }
        table.observations td,
        table.observations th { font-size: 12px; padding: 4px; }
    }

    table.observations td,
    table.observations th {
        border: 0.5px solid black;
        padding: 6px;
        text-align: center;
        font-size: 14px;
    }

    /* Edit / delete buttons in the last column */
    td.row-actions { white-space: nowrap; }
    .ab { font: inherit; font-size: 12px; padding: 3px 9px; border-radius: 6px; border: 1px solid #c9c9c9; background: #fff; color: #333; cursor: pointer; margin: 0 2px; }
    .ab:hover { background: #f0f0f0; }
    .ab.del { color: #b42318; border-color: #e4b4af; }
    .ab.ok { background: #2f7d4f; color: #fff; border-color: #2f7d4f; }
    .ab .ic { display: none; }
    tr.dup td { background: #fff6d6; }
    .dupnote { display: block; font-size: 11px; color: #8a6d00; }
    td select { font: inherit; font-size: 13px; padding: 2px 4px; }
    #edit-msg { font-size: 13px; color: #b42318; margin: 6px 0; min-height: 1em; }
    #edit-msg.ok { color: #2f7d4f; font-weight: 600; }
    #edit-msg.busy { color: #666; }

    /* Mobile (placed after the button rules so it wins) */
    @media (max-width: 640px) {
        /* Mobile: the timestamp column is hidden (same time as Date & Time) and buttons become icons */
        table.observations th:nth-child(3),
        table.observations td:nth-child(3) { display: none; }
        .ab { width: 32px; height: 30px; padding: 0; font-size: 15px; margin: 0 1px; }
        .ab .tx { display: none; }
        .ab .ic { display: inline; }
    }
</style>
</head>

<body>
<div class="page">

    <!-- Header with cat image, CAT OBSERVER, MAX and age + status card, today's tiles and week comparison.
         All built by cat_stats.js (image: max_the_cat.jpeg next to this file) -->
    <div id="cat-stats"></div>

    <h2>Today</h2>
    <div class="card">
        <div class="chart-wrap pie-wrap">
            <canvas id="cat-pie-chart"></canvas>
        </div>
    </div>

    <h2>Daily Summary – Last Seven Days</h2>
    <div class="card">
        <div class="chart-wrap">
            <canvas id="cat-chart"></canvas>
        </div>
    </div>

    <!-- Raw data: cat_stats.js reads its numbers from this table -->
    <details>
        <summary>All observations (<span id="obs-count">0</span>)</summary>

        <div id="current-datetime">
            Time now: <span id="current-time"></span>
        </div>

        <div id="edit-msg" role="status"></div>
        <table class="observations">
            <thead>
                <tr>
                    <th>Date & Time</th>
                    <th>Moving Direction</th>
                    <th>Timestamp (ms)</th>
                    <th>Actions</th>
                </tr>
            </thead>
            <tbody id="table-body">
                <!-- Data will be inserted here -->
            </tbody>
        </table>
    </details>

</div>

<!-- Chart.js must load before cat_stats.js -->
<script src="https://cdnjs.cloudflare.com/ajax/libs/Chart.js/4.4.1/chart.umd.min.js"></script>
<!-- ?v=... makes the browser reload cat_stats.js whenever the file changes (avoids an old cached copy) -->
<script src="cat_stats.js?v=<?php echo filemtime(__DIR__ . '/cat_stats.js'); ?>"></script>

<script>
const POLL_MS = 4000;  // how often new observations are checked for (main.py needs ~5 s after a passage anyway)
let editing = false;   // true while a row is being edited: pauses the polling so the edit isn't wiped
let loading = false;   // true while a request is running: a slow answer never stacks up new requests
let lastFp = '';       // fingerprint of the table from fetch_observations.php: the full list is only sent when it changes
let forceNext = false; // a forced rebuild asked for while a request was running is done right after it

async function loadData(force) {
    if (force === true) forceNext = true;
    if (editing || loading) return;
    loading = true;
    try {
        const forced = forceNext;
        const url = 'fetch_observations.php' + (lastFp && !forced ? '?fp=' + encodeURIComponent(lastFp) : '');
        const response = await fetch(url, { cache: 'no-store' });
        if (!response.ok) throw new Error('HTTP ' + response.status);
        const data = await response.json();
        if (data.unchanged) return;          // nothing new: no table rebuild, no redraw of the statistics
        lastFp = data.fp || '';
        const observations = data.observations || [];

        {
            if (forced) forceNext = false;
            const tbody = document.getElementById('table-body');
            tbody.innerHTML = '';

            const dups = findRepeats(observations);   // timestamps of rows that repeat the previous valid direction

            observations.forEach(row => {
                const tr = document.createElement('tr');
                const ts = String(row.timestamp);
                const dirTd = document.createElement('td');
                dirTd.dataset.dir = row.moving_direction;     // raw value (ENTRY/EXIT/INVALID) – read by cat_stats.js
                dirTd.textContent = dirLabel(row.moving_direction);
                if (dups.has(ts)) {
                    tr.classList.add('dup');
                    const note = document.createElement('span');
                    note.className = 'dupnote';
                    note.textContent = '⚠ repeats previous ' + dirLabel(row.moving_direction).split(' ')[0];
                    dirTd.appendChild(note);
                }
                const actTd = document.createElement('td');
                actTd.className = 'row-actions';
                showButtons(actTd, tr, row);

                const dtTd = document.createElement('td'); dtTd.textContent = formatTimestamp(row.timestamp);
                const tsTd = document.createElement('td'); tsTd.textContent = row.timestamp;
                tr.append(dtTd, dirTd, tsTd, actTd);
                tbody.appendChild(tr);
            });

            document.getElementById('obs-count').textContent = observations.length;
        }

        // The table is filled with new data: update statistics and charts right away
        if (window.CatStats) window.CatStats.dataChanged();
    } catch (err) {
        console.error('Failed to load data', err);
    } finally {
        loading = false;
        if (forceNext && !editing) loadData();   // a forced rebuild was asked for during the request: do it now
    }
}

const DIR_LABELS = { ENTRY: 'IN ←', EXIT: 'OUT →' };
const dirLabel = d => DIR_LABELS[String(d).toUpperCase()] || d;

// Rows that repeat the previous valid direction (e.g. two OUT in a row) – INVALID rows are ignored, like in the statistics
function findRepeats(observations) {
    const out = new Set();
    let last = null;
    [...observations].sort((a, b) => Number(a.timestamp) - Number(b.timestamp)).forEach(r => {
        const d = String(r.moving_direction).toUpperCase();
        if (d !== 'ENTRY' && d !== 'EXIT') return;
        if (d === last) out.add(String(r.timestamp));
        last = d;
    });
    return out;
}

let msgTimer = null;
function setMsg(text, kind) {            // kind: 'ok' (green), 'busy' (grey) or nothing (red = error)
    const el = document.getElementById('edit-msg');
    el.textContent = text || '';
    el.className = kind || '';
    clearTimeout(msgTimer);
    if (kind === 'ok') msgTimer = setTimeout(() => setMsg(''), 10000);
}

function mkBtn(cls, text, icon, title, onClick) {
    const b = document.createElement('button');
    b.type = 'button';
    b.className = 'ab ' + cls;
    b.title = title;
    b.innerHTML = '<span class="tx">' + text + '</span><span class="ic">' + icon + '</span>';
    b.addEventListener('click', onClick);
    return b;
}

function showButtons(actTd, tr, row) {
    actTd.replaceChildren(
        mkBtn('', 'Edit', '✎', 'Edit direction', () => startEdit(actTd, tr, row)),
        mkBtn('del', 'Delete', '🗑', 'Delete row', () => deleteRow(row))
    );
}

function startEdit(actTd, tr, row) {
    editing = true;
    setMsg('');
    const dirTd = tr.children[1];
    const sel = document.createElement('select');
    [['ENTRY', 'IN ←'], ['EXIT', 'OUT →'], ['INVALID', 'INVALID']].forEach(([v, l]) => {
        const o = document.createElement('option');
        o.value = v; o.textContent = l;
        if (v === String(row.moving_direction).toUpperCase()) o.selected = true;
        sel.appendChild(o);
    });
    dirTd.replaceChildren(sel);
    actTd.replaceChildren(
        mkBtn('ok', 'Save', '✓', 'Save', async () => {
            const was = dirLabel(row.moving_direction), now = dirLabel(sel.value);
            const okText = '✓ Row updated: ' + formatTimestamp(row.timestamp) + '  ' + was + ' → ' + now;
            if (await sendEdit({ action: 'update', timestamp: String(row.timestamp), direction: sel.value }, okText)) {
                editing = false; loadData(true);
            }
        }),
        mkBtn('', 'Cancel', '✕', 'Cancel', () => { editing = false; loadData(true); })
    );
    sel.focus();
}

async function deleteRow(row) {
    const when = formatTimestamp(row.timestamp) + ' ' + dirLabel(row.moving_direction);
    if (!confirm('Delete this observation?\n' + when)) return;
    const okText = '✓ Row deleted: ' + when;
    if (await sendEdit({ action: 'delete', timestamp: String(row.timestamp) }, okText)) loadData(true);
}

// Sends the change to edit_observation.php. The password is asked for once per browser session (sessionStorage).
async function sendEdit(payload, okText, retried) {
    let pw = null;
    try { pw = sessionStorage.getItem('editPw'); } catch (e) {}
    if (!pw) {
        pw = prompt('Password for editing observations:');
        if (pw === null || pw === '') return false;
    }
    setMsg('Saving…', 'busy');
    try {
        const res = await fetch('edit_observation.php', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json', 'X-Edit-Password': pw },
            body: JSON.stringify(payload)
        });
        if (res.status === 401) {
            try { sessionStorage.removeItem('editPw'); } catch (e) {}
            if (!retried) { setMsg('Wrong password – try again.'); return sendEdit(payload, okText, true); }
            setMsg('Wrong password.');
            return false;
        }
        const text = await res.text();
        let data = {};
        try { data = JSON.parse(text); } catch (e) {}
        if (!res.ok || !data.ok) {
            console.error('edit_observation.php answered', res.status, text.slice(0, 500));
            setMsg('Could not save: ' + (data.error || ('HTTP ' + res.status + (text ? ' – ' + text.replace(/<[^>]*>/g, ' ').trim().slice(0, 120) : ''))));
            return false;
        }
        try { sessionStorage.setItem('editPw', pw); } catch (e) {}
        setMsg(okText || 'Saved ✓', 'ok');
        return true;
    } catch (err) {
        console.error('edit_observation.php request failed', err);
        setMsg('Could not reach the server.');
        return false;
    }
}

function formatTimestamp(timestamp) {
    const ts = Number(timestamp);
    if (isNaN(ts)) {
        console.warn('Invalid timestamp:', timestamp);
        return '';
    }
    return new Date(ts).toLocaleString();
}

// Update current date and time every second
function updateDateTime() {
    document.getElementById('current-time').textContent = new Date().toLocaleString();
}

updateDateTime();
loadData();

// cat_stats.js runs all recurring updates with one timer and pauses them while the tab is hidden.
// The clock ticks on every whole second, new observations are checked for every POLL_MS.
if (window.CatStats && window.CatStats.schedule) {
    window.CatStats.schedule('clock', 1000, updateDateTime, { align: true });
    window.CatStats.schedule('observations', POLL_MS, loadData);
} else {                                    // cat_stats.js did not load: keep the table and clock working anyway
    setInterval(updateDateTime, 1000);
    setInterval(loadData, POLL_MS);
}
</script>

</body>
</html>
