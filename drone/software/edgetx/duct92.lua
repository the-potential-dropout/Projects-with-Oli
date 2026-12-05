-- Duct92 telemetry screen for EdgeTX (128x64 B/W radios such as RadioMaster Pocket)
-- Install: copy to SD card  /SCRIPTS/TELEMETRY/duct92.lua , select it as a telemetry screen.
-- Sensors come from Betaflight over CRSF/ELRS: RxBt (pack voltage), RQly (link %), 1RSS (dBm).

local V_FULL, V_LAND, V_EMPTY = 4.35, 3.35, 3.20   -- 1S LiHV under light load
local CAPACITY_MIN = 3.0                           -- usable minutes per 300 mAh pack (docs/BUDGET.md)

local function pct(v)
  if v <= V_EMPTY then return 0 end
  if v >= V_FULL then return 100 end
  return math.floor((v - V_EMPTY) / (V_FULL - V_EMPTY) * 100 + 0.5)
end

local function run(event)
  lcd.clear()
  local v = getValue("RxBt") or 0
  local lq = getValue("RQly") or 0
  local rssi = getValue("1RSS") or 0
  lcd.drawText(1, 1, "DUCT92", INVERS)
  lcd.drawText(48, 1, string.format("LQ %d%%  %ddBm", lq, rssi), SMLSIZE)
  local flags = DBLSIZE
  if v > 0 and v < V_LAND then flags = DBLSIZE + BLINK end
  lcd.drawText(1, 16, string.format("%.2fV", v), flags)
  local p = pct(v)
  lcd.drawText(70, 16, string.format("%d%%", p), DBLSIZE)
  lcd.drawRectangle(1, 40, 126, 8)
  lcd.drawFilledRectangle(2, 41, math.floor(124 * p / 100), 6)
  lcd.drawText(1, 52, string.format("~%.1f min left", CAPACITY_MIN * p / 100), SMLSIZE)
  if lq > 0 and lq < 70 then lcd.drawText(80, 52, "WEAK LINK", SMLSIZE + BLINK) end
  return 0
end

return { run = run }
