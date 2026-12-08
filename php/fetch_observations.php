<?php
# login credentials hidden as environment variables
$conn = new mysqli(getenv('DB_HOST'), getenv('DB_USER'), getenv('DB_PASS'), getenv('DB_NAME'));

header('Content-Type: application/json');
header('Cache-Control: no-store');

if ($conn->connect_errno) {
    http_response_code(500);
    echo json_encode(['error' => 'DB connection failed']);
    exit;
}

# All statistics are now calculated in cat_stats.js,
# so this file only needs to return the raw observations.
$query = "
    SELECT timestamp, movement_direction
    FROM observations
    ORDER BY timestamp DESC";
$result = $conn->query($query);

$data = [];
if ($result && $result->num_rows > 0) {
    $data = $result->fetch_all(MYSQLI_ASSOC);
}

$conn->close();

echo json_encode(['observations' => $data]);
