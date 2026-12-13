<h3>DSP Radio(RDA5807) and Internet Radio(XIAO ESP32S3 sense) with recording capability</h3>
<p><strong>概要</strong></p>
<p>FM DSPラジオとインターネットラジオを統合したセットを製作したので紹介する。<br>DSPラジオにはRDA5807FP（FM）を利用した（<a href="https://www.aitendo.com/product/4797">データシートの参照リンクあり</a>）。<br>インターネットラジオは既存のライブラリを利用し、DACとしてはPCM5102（モジュール）を利用している。<br>両者を、<a href="https://www.switch-science.com/products/8968">Seeed Studio XIAO ESP32S3 sense</a>で統合制御する。</p>
<p>DSPラジオとインターネットラジオをESP32S3 sense のSD cardに録音可能である。<br>操作には、Webブラウザを使用する。タクトスイッチ等による操作にも対応している。<br>開発はArduino IDE 2.1で行った。<br>使用したRDA5807用のライブラリは、<a href="https://github.com/pu2clr/RDA5807">こちら（pu2clr at GitHub）</a>にある。<br>なお、Arduino IDEのライブラリ管理からもインストール可能である。<br>I2SのライブラリaudioI2S（ver 3.0.12）は、<a href="https://github.com/schreibfaul1/ESP32-audioI2S">こちら（GitHub）</a>を利用している。</p>
<p><strong>機能概要</strong><br>・FMラジオとインターネットラジオを切替え可能である。出力切替えには　アナログスイッチ ADG884 を利用している。<br>・週間スケジュールを設定できる。曜日ごとに、開始時間、長さ（分）、ラジオ局又はインターネットラジオ局の番号、音量、終了後ON/OFF、録音の有無を設定する。<br>・ラジオ局とインターネットラジオ局の区別は（プログラムの局リスト表で定義した）番号で行う。51以上をインターネットラジオ局と判断し、50を引いてインターネットラジオ局の番号とする。</p>
<p>・週間スケジュールの設定は、PC、スマホ等のブラウザからXIAO ESP32S3（Webサーバー）にアクセスして行う。<br>・同様に、ラジオ局又はインターネットラジオ局の選局、音量の変更、ラジオのON/OFFは、ブラウザから行うことができる。<br>・週間スケジュールの設定により、目覚まし機能、スリープ機能が可能である。<br>・OLED表示装置に、日付、曜日、時刻、音量、ラジオのON/OFF、受信周波数、インターネットラジオ局の情報を表示する。<br>・XIAO ESP32S3から制御するPCF8574（I/O拡張）の特定のピンにタクトスイッチを接続すれば、選局、音量調節、スリープ、ラジオ局とインターネットラジオ局の切替えが可能である。<br>・受信周波数の範囲は、76－108MHzで、ワイドFM対応である。<br>・出力はオーディオジャック経由で小口径のスピーカー（ステレオ）を接続する。</p>
<p><strong>H/W構成</strong><br>・Seeed Studio XIAO ESP32S3 sense - コントローラ<br>・I2C接続  RDA5807FP<br>・I2C接続  PCF8574<br>・I2S接続  PCM5102モジュール　(UDA1334モジュールでも可)<br>・I2C接続  SSD1306（0.96インチ） 又は SH1106（1.3インチ） 128x64 OLED表示装置</p>
<p>・バッファアンプ NJM2073D　 ”ー”入力側を接地（コンデンサ経由）していないため、増幅率は極小になっていて、”ボルテージフォロア”的な動作である。入力に並列なコンデンサ（680PF）は発振防止用である。</p>
<p>・出力切替え  ADG884 アナログスイッチ<br>・Xtal発振器（32768Hz）、コンデンサ、抵抗類、オーディオジャック、タクトスイッチ等、配線類</p>
<p><strong>回路図</strong></p>
<p><img src="./20261013190302.png" width="1200" height="686" loading="lazy" title="" class="hatena-fotolife" itemprop="image"></p>
<p><strong>接続</strong><br>各コンポーネントの接続は回路図を参照のこと。<br>プルアップ抵抗（R3,R4）は配線の長さに注意すれば省略可である。<br>操作のためのタクトスイッチ等はJ9、J10（PCF8574のP0からP7）に接続する。</p>
<p>I2C接続のOLED表示装置（SSD1306又はSH1106）はJ2に接続する。</p>
<p>RDA5807とPCM5102のオーディオ出力は、各々J1とJ6に独立して出力される。</p>
<p>アナログスイッチADG884によりオーディオ出力を切替える場合はJ7に接続する。</p>
<p>なお、ADG884はオプショナルである。実装せずに、J1とJ6を物理的に切り替えても良い。</p>
<p>SPI接続の装置はJ3に接続できるが、XIAO ESP32S3 senseでは、SDカードと競合するので注意が必要である。</p>
<p>F1のポリヒューズは、容量を0.5Aとする。入手できない場合はジャンパー接続で良いが、必ず過電流制限機能付きのUSBアダプタ（J4、5V）を使用すること。</p>
<p>FMアンテナ回路（AE1）のTVSダイオード（D1）は室内アンテナでは不要であるが、戸外にアンテナを置く場合は、RDA5807を保護するため、接続を勧める。FM回路なので、寄生容量の小さな物（2、3PF以下）を選択すること。</p>
<p><strong>実装例</strong></p>
<p>ケースはタカチ電機工業のTWN7-5-11W（70x50x105、ABS、難燃）を前提にしている。</p>
<p>操作スイッチは、5接点（上下、左右、プッシュ）のモジュールを利用している。ステップドリルの丸穴で実装できるので便利である。</p>
<p>蓋側に取り付けているOLED表示装置は、SSD1306であるが、SH1106の方が大きくて見易い。</p>
<p>なお、このケースでは、このまま蓋をしてしまうので、カメラは使用不可である（カメラを使用する場合は蓋が透明なケースが良い。ただし、カメラを利用すると発熱し、密閉できないので注意が必要）。</p>
<p><img src="./20260702123215.jpg" width="1200" height="1134" loading="lazy" title="" class="hatena-fotolife" itemprop="image"></p>
<p><strong>基板</strong></p>
<p>ピンヘッダーと表面実装の部品を取り付けたところ。</p>
<p>左端のアナログスイッチADG884は、基板に直接ハンダ付けするのが難しい（失敗すると被害が大きい）ので、変換基板を利用している。</p>
<p>なお、本基板では、DSPラジオとインターネットラジオは独立して実装可能であり、必ずしも両方を実装する必要はない。</p>
<p>この基板は、上記のタカチのケースにネジ（M2）止めできる。</p>
<p>ガーバーデータは、<a  href="https://www.pcbway.com/project/shareproject/Trying_out_all_features_of_XIAO_ESP32S3_SENSE_1fe09987.html">PCBWayのプロジェクト</a>からダウンロード可。</p>
<p><iframe src="https://hatenablog-parts.com/embed?url=https%3A%2F%2Fwww.pcbway.com%2Fproject%2Fshareproject%2FTrying_out_all_features_of_XIAO_ESP32S3_SENSE_1fe09987.html" title="Trying_out_all_features_of_XIAO_ESP32S3_SENSE - Share Project - PCBWay" class="embed-card embed-webcard" scrolling="no" frameborder="0" style="display: block; width: 100%; height: 155px; max-width: 500px; margin: 10px 0px;" loading="lazy"></iframe><cite class="hatena-citation"><a href="https://www.pcbway.com/project/shareproject/Trying_out_all_features_of_XIAO_ESP32S3_SENSE_1fe09987.html">www.pcbway.com</a></cite></p>
<p><img src="./20260701150918.jpg" width="1200" height="812" loading="lazy" title="" class="hatena-fotolife" itemprop="image"></p>
<p><br><strong>制御プログラムの動作概要（下図）</strong></p>
<p>本機は、DSPラジオとインターネットラジオの２つの動作モードを持つ。起動時はDSPラジオのモードになり、FM放送を受信する。WiFiに接続し、時刻をタイムサーバーから読み込んで設定した後は週間スケジュールに基づいて動作する。</p>
<p>インターネットラジオのモードでは、インターネットラジオ局より受信したMP3のストリームをI2S信号に変換し、I2SのPORT1よりPCM5102に出力する（audioI2Sライブラリの機能）。</p>
<p>DSPラジオの録音時は、RDA5807のI2S出力信号を、ESP32S3 senseのI2S PORT0から読み込み、SDカードに書き込む。</p>
<p>SDカードの再生時（ブラウザより指示）は、指定されたWAVファイルを読み込み、I2S信号に変換してI2S PORT1よりPCM5102に出力する（audioI2Sライブラリの機能）。</p>
<p>インターネットラジオの録音では、「ESP32S3 sense I2S PORT0の出力をI2S PORT1に入力する」という操作が必要になる。</p>
<p>その手段として、ESP32S3のGPIOマトリクスの「出力を複製する」機能を利用している（下図の赤線）。</p>
<p>コードの一部を紹介して置く。説明は割愛するが、1行目は、GPIO1をGPIO3に複製出力するという意味である（詳細はAI検索で確認のこと）。</p>
<p><code>
      gpio_matrix_out(GPIO_NUM_3,  sig_from_gpio1,  false, false);<br>
      gpio_matrix_out(GPIO_NUM_4,  sig_from_gpio2,  false, false);<br>
      gpio_matrix_out(GPIO_NUM_43, sig_from_gpio44, false, false);<br>
</code></p>
<p>こうすることで、DSPラジオの録音のメカニズムがそのまま利用できる。</p>
<p><img src="./20260709104905.png" width="915" height="571" loading="lazy" title="" class="hatena-fotolife" itemprop="image"></p>
<p><strong>インストール</strong></p>
<ol>
<li>コードを、GithubよりZIP形式でダウンロード、適当なフォルダに展開する。</li>
<li>ArduinoIDEにおいて、ライブラリマネージャから以下を検索してインストールする</li>
<ul>
<li>Adafruit_BusIO</li>
<li>Adafruit_GFX</li>
<li>Adafruit_SSD1306　又は　Adafruit_SH110x</li>
<li>RDA5807</li>
</ul>
<li>追加のライブラリを、ZIP形式でダウンロード、ライブラリマネージャからインストールする</li>
<ul>
<li>TimeLib :  https://github.com/PaulStoffregen/Time</li>
<li>Audio　-　audioI2S（<strong>ver 3.0.12</strong>のこと）</li>
</ul>
<li>ArduinoIDEから<a title="xiao_esp32s3_sh116_i_d_b_radio_pcf8574_rc2.ino" aria-label="xiao_esp32s3_sh116_i_d_b_radio_pcf8574_rc2.ino, (File)" class="Link--primary" href="https://github.com/asmnoak/DSP_and_Internet_Radio_with_Recording_Capability_Using_Xiao_ESP32S3_sense/blob/main/xiao_esp32s3_sh116_i_d_b_radio_pcf8574_rc2.ino" data-discover="true" style="box-sizing: border-box; background-color: rgb(255, 255, 255); color: rgb(31, 35, 40) !important; text-decoration: none; font-family: 'Mona Sans VF', -apple-system, BlinkMacSystemFont, 'Segoe UI', 'Noto Sans Backtick Fix', 'Noto Sans', Helvetica, Arial, sans-serif, 'Apple Color Emoji', 'Segoe UI Emoji'; font-size: 14px; font-style: normal; font-variant-ligatures: normal; font-variant-caps: normal; font-weight: 400; letter-spacing: normal; orphans: 2; text-align: left; text-indent: 0px; text-transform: none; widows: 2; word-spacing: 0px; -webkit-text-stroke-width: 0px; white-space: nowrap;">xiao_esp32s3_sh116_i_d_b_radio_pcf8574_rc2.ino</a>を開く</li>
<li>ボードは”XIAO_ESP32S3”を選択する</li>
<li>「検証・コンパイル」に成功したら、一旦、「名前を付けて保存」を行う</li>
<li>利用するWiFiのアクセスポイントに合わせて、スケッチのssid、passwordを編集する。</li>
<li>ローカルのラジオ局の周波数"stnFreq"と局名"stnName"を設定する。</li>
<li>本機にロードする。</li>
<li>インターネットラジオのURLの設定は変数”station_url”と”station_name<span style="white-space: pre;">”であるが、</span><br>以下のブラウザ画面の”Preference Settings”からの変更をお勧めする。</li>
</ol>
<p><strong>操作</strong></p>
<p>操作はブラウザ及びタクトスイッチ等で行う。</p>
<p><strong>ブラウザの画面</strong></p>
<p>WiFiの設定後に、本機のIPアドレス（起動時に下の桁の部分が表示される）を指定して、ブラウザからアクセスすると、次に示すメイン画面が表示される。</p>
<p>メインの画面では、先頭に、DSPラジオかInternetラジオかを選択するボタンがある。現在、選択されている機能のボタンが緑色に表示される。</p>
<p>次に、録音・再生関連の操作画面に遷移する”Recording_Function”ボタンがある。</p>
<p>その下の、”Control Functions”のセクションは、各々表示されている操作を行うためのボタンである。これらは、タクトスイッチ等に割り当てて、マニュアルで操作することもできる。</p>
<p>"volume up"、”volume down”は音量の上げ下げ、"station change"はラジオ局あるいはインターネット局の切替えである。</p>
<p>"dsp_radio pwr_on_off"はDSPラジオのON/OFFを行う。"inet_sleep"は本機をスリープ状態にする（スリープ状態の解除は電源のON/OFFが必要）。</p>
<p>”Volume:1”は、現在のボリューム値を示し、””Respose:にはボタン操作に対する応答が表示される。</p>
<p>"Internet Radio Info"のセクションでは、インターネットラジオの情報を表示する。</p>
<p>"Now Playing:"は現在のインターネットラジオ局の受信設定である。</p>
<p>”Station List”は選択可能なインターネットラジオ局のURLリストである（５局まで）。</p>
<p>"Preference Settings"機能を利用してインターネットラジオ局のURLをURLリストに設定することができる。</p>
<p>URLリストの番号（1から5まで）、局名（英数10字まで）、URL（80字まで）を指定して、”TEST SET”ボタンを押すと、テスト受信ができる。正常受信が可能だった場合に、”SAVE”ボタンを押すとURLリストに保存される。</p>
<p>なお、URLリストの更新は、一旦、電源のON/OFFが必要である。</p>
<p><img src="./20261025144732.png" width="986" height="805" loading="lazy" title="" class="hatena-fotolife" itemprop="image"></p>
<p><strong>スケジュールの設定</strong></p>
<p>メイン画面の下方の"Schedule Setting"のセクションでは、週間の聴取スケジュールを設定することができる。まず、表示されている週間スケジュール表の曜日を選択（ラジオボタンをクリック）すると、入力エリアにその曜日のスケジュールが表示されるので、変更後、”SUBMIT”ボタンをクリックすると選択した曜日のスケジュールが変更される。</p>
<p>設定値の意味については、<a href="https://asmnoak.hatenablog.com/entry/2023/10/26/150200">週間スケジュールが可能なRDA5807 FM DSPラジオ</a>を参照のこと。なお、曜日を跨ったスケジュールは指定できない。</p>
<p>インターネットラジオ局を聴取スケジュールに含めたい場合は、ラジオ局の番号に、インターネットラジオ局の番号（URLリストの番号に50を加えた番号、"1"なら"51"）を指定する。</p>
<p>スケジュール録音する場合は、該当のエントリに、例えば"<span style="color: rgb(0, 0, 0); font-family: 'Noto Sans JP'; font-size: medium; font-style: normal; font-variant-ligatures: normal; font-variant-caps: normal; font-weight: 400; letter-spacing: normal; orphans: 2; text-align: start; text-indent: 0px; text-transform: none; widows: 2; word-spacing: 0px; -webkit-text-stroke-width: 0px; white-space: normal; text-decoration-thickness: initial; text-decoration-style: initial; text-decoration-color: initial; display: inline !important; float: none;">14:00,0,59,3,4"（開始時間、ラジオ局番号、長さ、オプション指定）の様に、５番目の</span><span style="color: rgb(0, 0, 0); font-family: 'Noto Sans JP'; font-size: medium;">オプション指定</span><span style="color: rgb(0, 0, 0); font-family: 'Noto Sans JP'; font-size: medium;">に"4"（録音）を指定する。</span></p>
<p><strong>録音と再生</strong></p>
<p>以下は録音・再生関連の操作画面である。先頭の”Back”でメイン画面に戻る。</p>
<p>”Start_DSP_recording”ボタンで、再生中のラジオ局（又はインターネットラジオ局）の録音を開始する。</p>
<p>”Stop_DSP_recording”ボタンは録音の停止をスケージュールする（実際の停止は１、２分後）。</p>
<p>録音時間は”Recording Time”で指定する（最大は１８０分、SDカードの残り時間に注意。なお、録音中にエラーになった場合、アクセス不可のファイルになり、最悪、SDカードのフォーマットが必要になるので注意のこと）。</p>
<p>録音したファイルのリストが下方に表示される。ファイル名は、「”mug”＋録音時間＋シーケンス番号＋拡張子」である。なお、画面上にリストされるファイル数は５０までである。</p>
<p>再生は、ファイル名（拡張子”WAV”）がリンクになっているのでクリックする。</p>
<p>”Stop_Play”ボタンは再生を停止する。”Forward_5_min”ボタンは再生を約5分間分先送りする。</p>
<p>各ファイルのリストの右にあるボタンは、該当のファイルを”DELETE”又は”RENAME”するボタンである。注意点として、”RENAME”時、拡張子を”WAV”から変更しないこと。本画面からアクセスできなくなる。</p>
<p>注意点として、インターネットラジオ局については、録音レベルが低目なので、再生時のボリュームを大き目にしておく必要がある。</p>
<p><img src="https://cdn-ak.f.st-hatena.com/images/fotolife/h/h_asmnoak/20261025/20261025144832.png" width="750" height="667" loading="lazy" title="" class="hatena-fotolife" itemprop="image"></p>
<p><strong>OLED表示装置の表示</strong></p>
<p>起動時には、プログラムのバージョンとWiFi接続時に無線ルーターから割り当てられたIPアドレスの下２桁が表示される。</p>
<p>WiFiに接続できない場合（SSID、PASSWORDを設定していない場合、無線ルーターがOFFの場合など）は”WiFi ERR”と表示される。この状態では、５分ごとに再接続を繰り返すモードになる。</p>
<p>WiFiに接続できた場合は、以下の表示となる。</p>
<p>①日付と曜日。インターネットラジオのモードでは数秒ごとにステーション名が表示される。</p>
<p>②時刻。インターネットラジオのモードでは数秒ごとに動作情報（”NET”、”SD”、”SLP”）とボリューム値が表示される。なお、インターネットの接続状態が悪い場合は、短い間隔で点滅する。</p>
<p>③通常は”V”と表示。録音時は”W”と表示。スリープ動作時は”SLP”と表示。インターネットラジオのモードでは数秒ごとにアーティスト名と曲名が表示される（③ー⑦に表示）。なお、日本語の時は、文字化けする（ブラウザでは日本語表示される）。</p>
<p>④ボリューム値。スリープモードでは残り時間（分）。</p>
<p>⑤DSPラジオの電源モード。”1”はON、”0”はOFF。</p>
<p>⑥周波数（MHz）。</p>
<p>⑦信号強度。”60”以上で概ね良好。”70”以上で良好。</p>
<p><img src="./20261212143655.png" width="419" height="259" loading="lazy" title="" class="hatena-fotolife" itemprop="image"></p>
<p><strong>タクトスイッチ等について</strong></p>
<p>操作ボタン（タクトスイッチ等）はPCF8574に接続する。プログラムの動作との関係を以下の表に示す。ボタンの配線は、2本の線の一方を”GND”に接続し、他方を下表に示したPCF8574の該当のPinに接続する。</p>
<table style="margin-left: auto; margin-right: auto; width: 87.619%; height: 406.688px;"><colgroup><col style="width: 26.6795%;"><col style="width: 24.3345%;"><col style="width: 48.9888%;"></colgroup>
<tbody>
<tr style="height: 36.1875px;">
<td><strong>Button</strong></td>
<td><strong>PCF8574のPin</strong></td>
<td><strong>説明</strong></td>
</tr>
<tr style="height: 36.1875px;">
<td>VOL-UP</td>
<td>P0</td>
<td>Volume増加</td>
</tr>
<tr style="height: 36.1875px;">
<td>VOL-DOWN</td>
<td>P1</td>
<td>Volume減少</td>
</tr>
<tr style="height: 36.1875px;">
<td>STATION ー</td>
<td>P2</td>
<td>
<p>受信局変更　ー方向</p>
<p>（録音中は録音の停止）</p>
</td>
</tr>
<tr style="height: 36.1875px;">
<td>STATION ＋</td>
<td>P3</td>
<td>
<p>受信局変更　＋方向</p>
<p>（録音中は録音の停止）</p>
</td>
</tr>
<tr style="height: 81px;">
<td>SLEEP＆REC</td>
<td>P4</td>
<td>
<p>SLEEP機能の ON/OFF</p>
<p>2回続けて押すと録音開始</p>
</td>
</tr>
<tr style="height: 36.1875px;">
<td>N/A</td>
<td>P5</td>
<td>ADG884の制御(Pin4,8)に使用</td>
</tr>
<tr style="height: 36.1875px;">
<td>N/A</td>
<td>P6</td>
<td>NC</td>
</tr>
<tr style="height: 36.1875px;">
<td>MODE</td>
<td>P7</td>
<td>DSPラジオとインターネットラジオの切替え。インターネットラジオのモードで押すとリスタートする</td>
</tr>
<tr style="height: 36.1875px;">
<td>N/A</td>
<td>INT</td>
<td>ESP32S3のGPIO42(Camera Module D11)に接続する</td>
</tr>
</tbody>
</table>
<p> </p>
<p><strong>ノイズ対策</strong></p>
<p>インターネットラジオのモードの時はWiFiが常時動作するので、NJM2073のバッファアンプにおいて、間欠的なノイズを拾ってしまう。特に小音量の場合に、このノイズが気になることがある。</p>
<p>対策として、以下の回路図に示した様に、C3、R9、R10を追加すると、このノイズを低減することができる。</p>
<p>C3は、NJM2073のピン２、４の直近に接続する。R9、R10については、ピン６、７側のリード線は出来るだけ短くする。基板を利用した場合は、パターンをカットして、それぞれR９、R10でカット部分を繋ぐような形になる。</p>
<p><img src="./20261201210447.png" width="733" height="355" loading="lazy" title="" class="hatena-fotolife" itemprop="image"></p>
<p><strong>XIAO ESP32S3（カメラモジュールなしのモデル）への対応</strong></p>
<p>録音・再生機能を利用しなければ、XIAO ESP32S3も利用可能である。ただし、以下、2点、プログラムの修正が必要である。</p>
<p>１点目は、プログラムからSDカード装置の初期化を行わないこと。これには、初期化のための手続き呼び出し”SDCardInit();”をコメント化する。これにより、SDカードのSPIインターフェースで利用しているESP32S3のGPIO8、9、10が使用可能になる。</p>
<p>次に、これらのうちの一つを、PCF7584の割り込みピンに割り当てる。</p>
<p>例えば、プログラムの”#define PCF_INT_PIN” を”9”に変更し、実際の配線では、PCF7584の割り込みピン”INT”と”GPIO9”を接続（ピンヘッダー間の接続）する。</p>
<p> </p>
<p><strong>注意事項</strong><br>・一通りの動作は確認していますが、まだ、bugはあると思います。</p>
<p>・SDカードは書き込みエラーで再フォーマットが必要になるケースがあるので専用としてください。なお、ESP32S3 senseがサポートする容量は32GBまでです。<br>・動作を保証するものではありませんので、利用の際は、自己責任でお楽しみください。</p>
