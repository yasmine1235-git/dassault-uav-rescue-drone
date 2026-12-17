-- boundary_kill.lua : coupe les moteurs si le drone sort de la limite extérieure du terrain.
-- Limite extérieure : polygone en mètres (nord, est) depuis le point de départ, à régler sur place.
-- Le drone est coupé après 5 mesures de suite hors de la limite (1 s à 5 Hz) :
-- un saut isolé de position ne coupe pas le drone.
local OUTER = { {-30, -25}, {70, -25}, {70, 25}, {-30, 25} }
local PERIOD_MS = 200
local N_OUT = 5
local count = 0

local function inside(n, e)
  local c = false
  local j = #OUTER
  for i = 1, #OUTER do
    local ni, ei = OUTER[i][1], OUTER[i][2]
    local nj, ej = OUTER[j][1], OUTER[j][2]
    if ((ei > e) ~= (ej > e)) and (n < (nj - ni) * (e - ei) / (ej - ei) + ni) then c = not c end
    j = i
  end
  return c
end

local function update()
  if not arming:is_armed() then count = 0; return update, PERIOD_MS end
  local loc = ahrs:get_location()
  local home = ahrs:get_home()
  if loc and home then
    local d = home:get_distance_NE(loc)
    if inside(d:x(), d:y()) then
      count = 0
    else
      count = count + 1
      if count >= N_OUT then
        gcs:send_text(0, "Sortie du terrain : moteurs coupes")
        arming:disarm()
        count = 0
      end
    end
  end
  return update, PERIOD_MS
end

gcs:send_text(6, "boundary_kill charge")
return update, 1000
