トマト収穫ロボット：モーター単体・正逆回転とSPEEDの引き継ぎ

対象：Windows PC、Raspberry Pi Pico 2 W、PDBA-30Fドライバー。
このセットはモーター単体の机上試験用です。リミットスイッチは読みません。
ラックやロボットからモーターを外して台に固定し、低速で使ってください。
ロボットに戻す前にリミットスイッチと本番用プログラムを戻し、原点方向を確認してください。

■ ファイル
  bench_speed_check\bench_speed_check.ino  Picoに入れるArduino用スケッチ
  bench_direction_control.py                Windowsの操作画面

■ Windowsで操作画面を起動する
1. ZIPは右クリックして「すべて展開」します。ZIPの中から直接実行しません。
2. 展開したフォルダーを開き、bench_direction_control.py が見えることを確認します。
3. エクスプローラー上のアドレス欄をクリックし、powershell と入力してEnter。
4. 開いたPowerShellで次の2行を1行ずつ実行します。1行目は初回だけです。

   py -m pip install pyserial
   py ".\bench_direction_control.py"

   py が使えず python が使える環境では、両方の行で py を python に替えます。
   Pythonが入っていない場合は Windows向けのPython 3を準備してください。
   https://www.python.org/downloads/windows/
   https://pyserial.readthedocs.io/en/latest/pyserial.html#installation

■ Picoの接続と動作確認
1. ドライバーの24 V電源はOFFのまま、Picoをデータ通信対応のUSBケーブルで接続します。
2. Arduino IDEのシリアルモニターなど、PicoのCOMを開いているアプリは閉じます。
3. 操作画面で「一覧更新」→PicoのCOMを選ぶ→「接続」。
   COM番号はPCによって異なります。不明なら、Picoを抜き差しして増減するCOMを探します。
4. 「累積パルス」「rpm」が表示されることを確認します。
   24 Vを入れずに「操作を有効にする」を押し、F／Rの押下と解放でPicoのLEDが点灯／消灯するか確認できます。
5. モーター単体での固定・軸の周囲・低速設定を確認してから、24 Vを入れて試します。
   FはCN2の1番側、RはCN2の2番側。ロボットの前進・後退は取り付け向きで変わります。
   押している間だけ運転指令（最大10秒）。離すと停止指令。Escで操作無効。
   次は5秒以上待ち、軸が完全に止まったことを確認してからキーを押し直します。
   回転中に累積パルスが増え、停止後にrpmが0へ戻ればSPEEDの動作確認OKです。
   逆回転でも累積パルスは増えます。SPEED信号だけでは回転方向は分かりません。

■ Picoへの書き込みが必要な場合だけ
引き継いだPicoにこの版が入っていれば、PCを替えても書き込み直す必要はありません。
未書き込みの場合は、24 VをOFFにし、Arduino IDEで bench_speed_check.ino を開きます。
ボード「Raspberry Pi Pico 2 W」を選び、Picoのポートを選んで「アップロード（→）」します。
ボードが一覧にない場合は、Arduino-Picoのボードを導入してください。
https://arduino-pico.readthedocs.io/en/latest/install.html
「Picoの応答なし」ならCOMと書き込みを確認します。
「旧スケッチでは表示できません」なら、正逆回転だけの旧版が入っているので、
SPEEDも確認するにはこのZIPの bench_speed_check.ino に書き換えます。

■ 既存配線の確認用（変更は24 V・USBを両方外してから）
CN2は信号用：1番＝F側C1815のC、2番＝R側C1815のC、6番＝信号GND、11番＝SPEED。
CN1の24 Vはドライバー用で、Picoやブレッドボードには入れません。
Picoの物理19番（GP14）→ F側1 kΩ → ベース。
Picoの物理20番（GP15）→ R側1 kΩ → ベース。
Picoの物理22番（GP17）→ SPEED用C1815のC。CN2の11番とは直結しません。
Picoの物理36番（3V3 OUT）→ 10 kΩ → SPEED用C1815のC。
Picoの物理40番（VBUS）→ 1 kΩ → CN2の11番と同じ点 → 10 kΩ → SPEED用C1815のB。
各C1815のEは共通GND。各C1815のBとEの間に10 kΩ。
共通GNDはPicoの物理13番（GP13ではない）などのGNDと、ドライバーのCN2・6番を接続。
