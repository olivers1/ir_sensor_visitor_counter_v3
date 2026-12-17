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

    <h2>Last Seven Days</h2>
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

        <table class="observations">
            <thead>
                <tr>
                    <th>Date & Time</th>
                    <th>Moving Direction</th>
                    <th>Timestamp (ms)</th>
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
async function loadData() {
    try {
        const response = await fetch('fetch_observations.php', { cache: 'no-store' });
        if (!response.ok) throw new Error('HTTP ' + response.status);
        const data = await response.json();
        const observations = data.observations || [];

        const tbody = document.getElementById('table-body');
        tbody.innerHTML = '';

        observations.forEach(row => {
            const tr = document.createElement('tr');
            const dirLabels = { ENTRY: 'IN ←', EXIT: 'OUT →' };
            [formatTimestamp(row.timestamp), row.movement_direction, row.timestamp].forEach((value, i) => {
                const td = document.createElement('td');
                if (i === 1) {                       // visa IN/OUT, men behåll rådata i data-dir för statistiken
                    td.dataset.dir = value;
                    td.textContent = dirLabels[String(value).toUpperCase()] || value;
                } else {
                    td.textContent = value;
                }
                tr.appendChild(td);
            });
            tbody.appendChild(tr);
        });

        document.getElementById('obs-count').textContent = observations.length;

        // The table is filled now: update statistics and charts right away
        if (window.CatStats) window.CatStats.refresh();
    } catch (err) {
        console.error('Failed to load data', err);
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
setInterval(updateDateTime, 1000);

loadData();
setInterval(loadData, 10000);   // fetch new observations every 10 seconds
</script>

</body>
</html>
