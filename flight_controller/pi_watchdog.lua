-- pi_watchdog.lua : surveillance du Raspberry Pi par le contrôleur de vol.
-- Si le Pi (composant MAVLink 191) n'envoie plus de HEARTBEAT pendant plus de 3 s
-- alors que le drone est armé en mode Guided (le mode piloté par le Pi),
-- le contrôleur passe en mode RTL (retour au départ) et prévient la station sol.
local PI_COMPID   = 191
local TIMEOUT_MS  = 3000
local MODE_GUIDED = 4
local MODE_RTL    = 6
local HEARTBEAT   = 0

mavlink:init(10, 1)
mavlink:register_rx_msgid(HEARTBEAT)

local last_ms = nil

-- Le message reçu suit la structure interne de MAVLink : 2 octets de somme de contrôle,
-- puis marqueur, longueur, drapeaux (2), numéro, identifiant système, identifiant composant.
local function ids(msg)
  return string.byte(msg, 8), string.byte(msg, 9)
end

local function update()
  local now = millis():toint()
  while true do
    local msg = mavlink:receive_chan()
    if not msg then break end
    local _, comp = ids(msg)
    if comp == PI_COMPID then
      if last_ms == nil then gcs:send_text(6, "Watchdog: Pi detecte") end
      last_ms = now
    end
  end
  if last_ms and arming:is_armed() and vehicle:get_mode() == MODE_GUIDED
     and (now - last_ms) > TIMEOUT_MS then
    gcs:send_text(2, "Watchdog: Pi silencieux, retour RTL")
    vehicle:set_mode(MODE_RTL)
    last_ms = now
  end
  return update, 100
end

gcs:send_text(6, "Watchdog Pi charge")
return update, 1000
