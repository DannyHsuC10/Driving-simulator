# LP03 LibreCorsa 渲染

用瀏覽器回放遙測，或以 Python 14 DOF 模型即時試駕。公開版搭配簡化車輛參數、LP03 車身與四輪 STL，以及 FSAE A 2025 賽道。

## GitHub Pages 試駕

開啟 [LP03 Open Car 線上試駕](https://dannyhsuc10.github.io/Driving-simulator/) 即可看到車輛和賽道。物理引擎載入後，按**Start Driving**，用 WASD、方向鍵或標準映射手把駕駛。支援重置、切換鏡頭和調整車輛設定。

線上版使用 WebGL 2 繪圖，並透過 Pyodide 在每個瀏覽器分頁內執行相同的 14 DOF 求解器。GitHub Actions 會將 Open Car 試駕版建置到 GitHub Pages。

在 **Vehicle Setup** 的 **Input Response** 區塊，可分別勾選 **Quadratic steering** 和 **Quadratic throttle**，再按 **Apply and Reset**。勾選後，50% 的平滑輸入會輸出 25% 的轉向或油門，滿輸入仍輸出 100%。預設使用線性曲線。

## 在 Windows 啟動

- **回放**：雙擊 `Start-Replay.bat`，在瀏覽器按**Play**，也可拖曳時間軸或切換鏡頭。預設顯示一圈由程式產生的示範遙測。
- **即時試駕**：雙擊 `Start-Live.bat`，按**Start Driving**，用 WASD 或方向鍵駕駛。車速、油煞與四輪輪荷都讀自 Python 模擬。**Reset**回到起點。切換視窗或遺失瀏覽器連線會暫停試駕。
- **Logitech F310**：把手把底部開關撥到 `X`（XInput），插上 USB，在 Chrome 或 Edge 打開即時試駕頁面。先按一下手把上的按鈕，看到**Controller connected**後再點**Start Driving**。左搖桿左右轉向，RT 控制油門，LT 控制煞車。拔除手把會釋放手把輸入，仍可用鍵盤操控。
- **車輛設定**：即時試駕時點左上方的齒輪，右側會展開設定。可調電壓、減速比、煞車比例、踏板力，以及 ABS、TCS 和空力。四輪胎壓與靜態外傾角由車輛設定檔提供。開啟時會暫停，未套用就收起會繼續原本的試駕。按 **Apply and Reset** 會更新求解器並回到起點，設定保留到本次伺服器關閉。
- **輸入反應時間**：車輛設定可分別調整油門、煞車、轉向，預設依序為 0.40、0.30、0.40 秒，代表輸入從零變到滿量程的時間。設為 0 秒會取消該項的平滑，讓鍵盤或手把的目標值在下一次物理更新生效。

需要支援 WebGL 2 的瀏覽器、Python 3.10 以上、NumPy 和 openpyxl。啟動器也支援已安裝的 Codex Python。第一次啟動會從 npm 取得固定版本的 Three.js，驗證 SHA-256 後存入本資料夾的 `.cache`。回放與試駕各自監聽本機的 8765 與 8766 埠。可用 Ctrl+C 關閉啟動視窗中的伺服器。

從專案根目錄手動啟動：

```powershell
py -3 -m pip install -r LP03LibreCorsa/requirements.txt
py -3 -B LP03LibreCorsa/serve.py
py -3 -B LP03LibreCorsa/serve.py --live
```

### 車輛參數與本機資料

即時試駕與回放都預設使用 [`open_car/vehicle.json`](open_car/vehicle.json) 的公開簡化車輛，搭配 [`open_car/stl/`](open_car/stl/) 內的 LP03 車身與四輪原始幾何，以及 [`fsae_A_2025.csv`](open_car/fsae_A_2025.csv) 賽道。懸吊、MF6.1 輪胎與固定 CL／CD 空力使用公開設定，四輪預設胎壓為 55 kPa。馬達直接讀取公開的 [`motor_speed_vs_torque.xlsx`](open_car/motor_speed_vs_torque.xlsx)，首張工作表的 `speed` 和 `torque` 分別為 RPM 和馬達軸端 N·m。在頁首選擇 **Local Car** 時才會載入本地資料。若本地車輛無法載入，頁面會返回 **Open Car** 並收起本地車輛選項。`--demo` 可直接以公開版啟動並隱藏本地車輛選項。

本地車輛優先讀取 `local_car/vehicle.json`，其次使用同一專案內的 14 DOF 桌面工作台設定。個人設定、模型和遙測可放在 `local_car/` 或 `open_car/local/`，兩個資料夾都由 Git 忽略。從專案根目錄可這樣啟動另一份自訂車輛設定：

```powershell
py -3 -B LP03LibreCorsa/serve.py --live --config LP03LibreCorsa/local_car/vehicle.json
```

車輛設定中的相對資料路徑以該 JSON 所在的目錄為基準。使用既有車輛資料時，也可用 `--config` 直接指定 `Vehicle14DOFLab/lp03.local.json`。

公開版簡化空力在 [`open_car/vehicle.json`](open_car/vehicle.json) 的 `aero.coefficients` 設定。`CL0` 是固定升力係數，負值代表下壓力。`CD0` 是固定阻力係數，`rho` 是空氣密度（kg/m³），`area` 是參考面積（m²）。

- `--replay 路徑` 指定包含車身與四輪狀態欄位的遙測 CSV。
- `--track 路徑 --width 公尺` 指定與錄製或試駕相同的封閉 LINE／ARC 賽道，預設寬度為 5 m。
- `--mesh-dir 路徑` 載入自訂車身與四輪 STL。檔名須分別以 `body.stl`、`wheel_fl.stl`、`wheel_fr.stl`、`wheel_rl.stl`、`wheel_rr.stl` 結尾。
- `--port 埠號` 更改埠號。加上 `--no-open` 可手動開啟終端印出的本機網址。

## 渲染

手把沿用 [LibreCorsa 的瀏覽器 Gamepad API 配置](https://github.com/librecorsa/librecorsa#controls)，使用 [W3C 標準映射](https://www.w3.org/TR/gamepad/#remapping)，不需另裝手把橋接程式。

`golden-hour.js` 改編自 LibreCorsa 的固定 MIT 版本，保留 AgX 色調映射、經典天空、環境反射、霧與級聯陽光陰影。瀏覽器使用軟體繪圖時，即時模式會降低解析度並關閉陰影。Python 試駕仍以平坦路面運算，路面邊線及交通錐是畫面元素。

[LibreCorsa 原始碼及版本](https://github.com/librecorsa/librecorsa/blob/0b3dbd9b102dc318ff7e98cce9cbf328fab5e879/src/lib/render/golden-hour-environment.ts) · [LibreCorsa MIT 授權](LICENSE-LibreCorsa) · [Three.js MIT 授權](https://github.com/mrdoob/three.js/blob/r187/LICENSE)

## 即時試駕效能

使用 Intel Core Ultra 7 155H 與 Intel Arc 硬體加速，在無介面的 Chrome 執行約 11.3 秒的固定加速、轉向與煞車操作。720p 各量兩輪，1080p 量一輪。

| 測試 | 實繪 FPS | 輸入延遲中位數 | 模擬速度 |
| --- | ---: | ---: | ---: |
| 優化前，1280×720 | 30.2–34.6 | 121.6–133.8 ms | 0.715–0.770× |
| 優化後，1280×720 | 57.4–60.0 | 23.2–31.2 ms | 1.00× |
| 優化後，1920×1080 | 58.9 | 23.5 ms | 1.00× |

FPS 以實際送出 WebGL 繪製命令的幀計算。輸入延遲從瀏覽器收到 W 或 S 的按鍵事件算起，到第一個顯示油門或煞車變化的繪製幀。這項量測不含螢幕掃描輸出。模擬速度以 Python 推進的模擬時間除以實際經過時間計算。

新版使用進程內高解析度時鐘安排物理更新，並允許短暫逾時後追趕。伺服器在物理步完成時主動推送狀態，按鍵變化也會立即排入傳送。輪胎力熱路徑改用四輪純量運算，沿用 MF6.1.2 公式、車輛設定與原積分步長。對照測試覆蓋不同輪荷、四輪胎壓、滑移、外傾和一段完整試駕遙測。

從專案根目錄執行 `py -3 -B -m unittest discover -s LP03LibreCorsa -p "test_*.py"` 可重跑輪胎力及整車對照測試。純量輪胎公式沿用原輪胎模組的 [GPL-3.0 授權](../Vehicle14DOFLab/_vendor/pacejka/LICENSE)。
