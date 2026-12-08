<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Cat ObServer</title>
<style>
    body {
        font-family: helvetica, arial, sans-serif;
        color: #1a1a1a;
        background: #ffffff;
        margin: 16px;
    }

    .page {
        max-width: 960px;
    }

    /* Container for ASCII cat + title */
    .header-container {
        display: flex;
        align-items: center;
        justify-content: left;
        margin-bottom: 4px;
    }

    .ascii-cat {
        font-family: monospace;
        margin: 0 20px 0 0;
        line-height: 1;
    }

    h1 {
        margin: 0;
    }

    h2 {
        font-size: 16px;
        margin: 28px 0 10px;
    }

    .subtitle {
        font-size: 14px;
        color: #666666;
        margin: 0 0 16px;
    }

    /* Containers for the charts: fixed height and position: relative (required by Chart.js / cat_stats.js) */
    .chart-wrap {
        position: relative;
        height: 340px;
        width: calc(100% - 2.5cm);
        background: #ffffff;
    }

    .pie-wrap {
        height: 320px;
    }

    #current-datetime {
        font-size: 14px;
        margin: 6px 0;
    }

    details summary {
        cursor: pointer;
        font-weight: 600;
        font-size: 16px;
        margin: 28px 0 10px;
    }

    table.observations {
        border-collapse: collapse;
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

    <div class="header-container">
        <pre class="ascii-cat">
 /\_/\
( o.o )
 > ^ <
        </pre>
        <h1>Cat ObServer</h1>
    </div>
    <p class="subtitle">Max · <span id="cat-age"></span></p>

    <!-- Status card, today's tiles and week comparison (cat_stats.js) -->
    <div id="cat-stats"></div>

    <h2>Today</h2>
    <div>
        <div class="chart-wrap pie-wrap">
            <canvas id="cat-pie-chart"></canvas>
        </div>
    </div>

    <h2>Last 7 days</h2>
    <div>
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
                    <th>Timestamp (ms)</th>
                    <th>Date & Time</th>
                    <th>Movement Direction</th>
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
<script src="cat_stats.js"></script>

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
            [row.timestamp, formatTimestamp(row.timestamp), row.movement_direction].forEach(value => {
                const td = document.createElement('td');
                td.textContent = value;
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
setInterval(loadData, 5000);
</script>

</body>
</html>
