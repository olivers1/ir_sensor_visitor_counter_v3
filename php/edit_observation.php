<?php
/*
 * edit_observation.php – ändra eller ta bort en rad i observations-tabellen (anropas från index.php).
 *
 * Databasuppgifterna läses från samma miljövariabler som fetch_observations.php (SetEnv i .htaccess):
 *   SetEnv DB_HOST ...   SetEnv DB_USER ...   SetEnv DB_PASS ...   SetEnv DB_NAME ...
 * Lösenordet för redigering sparas som en hash (aldrig i klartext) i samma .htaccess:
 *   1. Skapa hashen:  php -r "echo password_hash('ditt-lösenord', PASSWORD_DEFAULT);"
 *   2. Lägg till i .htaccess (med enkla citattecken, hashen innehåller $):
 *        SetEnv EDIT_PASSWORD_HASH '$2y$10$...hela hashen...'
 *   Saknas EDIT_PASSWORD_HASH nekar filen alla anrop.
 * Kontrollera att TABLE/COL_* nedan stämmer med din databas.
 * Anropet sker över vanlig HTTP i ditt lokala nätverk: använd HTTPS om sidan nås utanför hemmet.
 *
 * Anrop (POST, JSON):  { "action": "update", "timestamp": "1796734897487", "direction": "EXIT" }
 *                      { "action": "delete", "timestamp": "1796734897487" }
 * Lösenordet skickas i headern X-Edit-Password.
 */

function env(string $k): string {
    $v = getenv($k);
    if ($v === false || $v === '') $v = $_SERVER[$k] ?? $_SERVER['REDIRECT_' . $k] ?? '';   // SetEnv hamnar ibland i $_SERVER
    return (string)$v;
}

// ---------- Inställningar ----------
const TABLE       = 'observations';
const COL_TS      = 'timestamp';
const COL_DIR     = 'movement_direction';
const ALLOWED_DIR = ['ENTRY', 'EXIT', 'INVALID'];
// -----------------------------------

header('Content-Type: application/json; charset=utf-8');
header('Cache-Control: no-store');

function fail(int $code, string $msg): void {
    http_response_code($code);
    echo json_encode(['ok' => false, 'error' => $msg]);
    exit;
}

if ($_SERVER['REQUEST_METHOD'] !== 'POST') fail(405, 'Use POST');
$hash = env('EDIT_PASSWORD_HASH');
if ($hash === '') fail(503, 'Set EDIT_PASSWORD_HASH in .htaccess first');

$pw = $_SERVER['HTTP_X_EDIT_PASSWORD'] ?? '';
if (!password_verify($pw, $hash)) {
    sleep(1);                                    // bromsar gissning av lösenord
    fail(401, 'Wrong password');
}

$in = json_decode(file_get_contents('php://input'), true);
if (!is_array($in)) fail(400, 'Invalid JSON');
$action = $in['action'] ?? '';
$ts     = (string)($in['timestamp'] ?? '');
if (!preg_match('/^\d{10,16}$/', $ts)) fail(400, 'Invalid timestamp');
if (!in_array($action, ['update', 'delete'], true)) fail(400, 'Unknown action');
$dir = strtoupper((string)($in['direction'] ?? ''));
if ($action === 'update' && !in_array($dir, ALLOWED_DIR, true)) fail(400, 'Invalid direction');

mysqli_report(MYSQLI_REPORT_ERROR | MYSQLI_REPORT_STRICT);   // fel kastas som mysqli_sql_exception
try {
    $conn = new mysqli(env('DB_HOST'), env('DB_USER'), env('DB_PASS'), env('DB_NAME'));   // samma anslutning som fetch_observations.php
    $conn->set_charset('utf8mb4');

    if ($action === 'update') {
        $st = $conn->prepare('UPDATE `' . TABLE . '` SET `' . COL_DIR . '` = ? WHERE `' . COL_TS . '` = ?');
        $st->bind_param('ss', $dir, $ts);
    } else {   // delete
        $st = $conn->prepare('DELETE FROM `' . TABLE . '` WHERE `' . COL_TS . '` = ?');
        $st->bind_param('s', $ts);
    }
    $st->execute();
    $n = $st->affected_rows;
    $st->close();

    // affected_rows är 0 om inget ändrades (t.ex. samma värde igen) – kontrollera då att raden finns
    if ($n === 0 && $action === 'update') {
        $c = $conn->prepare('SELECT COUNT(*) FROM `' . TABLE . '` WHERE `' . COL_TS . '` = ?');
        $c->bind_param('s', $ts);
        $c->execute();
        $c->bind_result($n);
        $c->fetch();
        $c->close();
    }
    $conn->close();
    if ($n === 0) fail(404, 'Row not found');
    echo json_encode(['ok' => true, 'changed' => (int)$n]);
} catch (mysqli_sql_exception $e) {
    error_log('edit_observation.php: ' . $e->getMessage());
    fail(500, 'Database error');
}
