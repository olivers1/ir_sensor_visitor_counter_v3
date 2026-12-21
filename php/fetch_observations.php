<?php
// v2.0 2026-12-21: sends the whole list only when something has changed.
// Every answer carries "fp", a fingerprint of the table (number of rows, latest timestamp and a checksum over
// all timestamps and directions, so an edited direction also changes it). index.php sends its latest fp as
// ?fp=...; if the table is unchanged the answer is just {"fp": "...", "unchanged": true}.
// Without ?fp the full list is always returned.
// Login credentials come from SetEnv in .htaccess (DB_HOST, DB_USER, DB_PASS, DB_NAME).

header('Content-Type: application/json; charset=utf-8');
header('Cache-Control: no-store');

function fail($message) {
    http_response_code(500);
    echo json_encode(['error' => $message]);
    exit;
}

mysqli_report(MYSQLI_REPORT_OFF);
$conn = @new mysqli(getenv('DB_HOST'), getenv('DB_USER'), getenv('DB_PASS'), getenv('DB_NAME'));
if ($conn->connect_errno) {
    fail('DB connection failed');
}

// Fingerprint: cheap compared with sending every row
$res = $conn->query("
    SELECT COUNT(*) AS n,
           COALESCE(MAX(timestamp), 0) AS mx,
           COALESCE(SUM(CRC32(CONCAT(timestamp, ':', moving_direction))), 0) AS ck
    FROM observations");
if (!$res) {
    fail('query failed (error ' . $conn->errno . ')');   // e.g. 1054 = the column moving_direction is missing
}
$f = $res->fetch_assoc();
$fp = $f['n'] . '-' . $f['mx'] . '-' . $f['ck'];

if (isset($_GET['fp']) && $_GET['fp'] === $fp) {
    $conn->close();
    echo json_encode(['fp' => $fp, 'unchanged' => true]);
    exit;
}

// All statistics are calculated in cat_stats.js, so only the raw observations are returned
$result = $conn->query("
    SELECT timestamp, moving_direction
    FROM observations
    ORDER BY timestamp DESC");
if (!$result) {
    fail('query failed (error ' . $conn->errno . ')');
}
$data = $result->fetch_all(MYSQLI_ASSOC);
$conn->close();

echo json_encode(['fp' => $fp, 'observations' => $data]);
