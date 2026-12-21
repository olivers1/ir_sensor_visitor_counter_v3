<?php
// v1.2 2026-12-21: clearer error messages (1142 can also mean a missing table). Returns the IR sensors' current state as JSON for cat_stats.js (the "IR sensors" tile).
// main.py writes the table sensor_status: one row per sensor, state TRIG (blocked) or NO_TRIG (free),
// updated on every change and otherwise every 5 seconds.
// now_ms is the Pi's own clock, so the page can tell whether the data is fresh regardless of the viewer's clock.
// Database credentials come from SetEnv in .htaccess (DB_HOST, DB_USER, DB_PASS, DB_NAME), like fetch_observations.php.

header('Content-Type: application/json; charset=utf-8');
header('Cache-Control: no-store');

function fail($message) {
    http_response_code(500);
    echo json_encode(['error' => $message]);
    exit;
}

if (getenv('DB_USER') === false || getenv('DB_NAME') === false) {
    fail('DB_USER / DB_NAME are not set for this file (SetEnv in .htaccess)');
}

mysqli_report(MYSQLI_REPORT_OFF);
$conn = @new mysqli(getenv('DB_HOST'), getenv('DB_USER'), getenv('DB_PASS'), getenv('DB_NAME'));
if ($conn->connect_errno) {
    fail('database connection failed (error ' . $conn->connect_errno . ')');
}

$res = $conn->query('SELECT sensor_id, state, value, updated_ms FROM sensor_status ORDER BY sensor_id');
if (!$res) {
    if ($conn->errno == 1146) fail('the table sensor_status does not exist – start main.py v1.1 or create it by hand');
    // MariaDB answers 1142 also when the table is missing, if the user has no rights to it: both causes are named
    if ($conn->errno == 1142) fail('no access to sensor_status: the table may be missing, or the web database user needs GRANT SELECT');
    fail('query failed (error ' . $conn->errno . ')');
}

$sensors = [];
while ($row = $res->fetch_assoc()) {
    $sensors[] = [
        'id'         => (int)$row['sensor_id'],
        'state'      => $row['state'],
        'value'      => (int)$row['value'],
        'updated_ms' => (int)$row['updated_ms'],
    ];
}
$conn->close();

echo json_encode([
    'now_ms'  => (int)round(microtime(true) * 1000),
    'sensors' => $sensors,
]);
