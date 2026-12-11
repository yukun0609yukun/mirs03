# 気分返答・ひとりごとの全音声化パッチ v2（yukun向け適用手順）

作成: 2026-12-11 ／ 対象: `ipad_talk/talk_server.py` と `ipad_talk/mood.html`（`yukun_release_20261208` 基準）

## 1. 何が変わるか（v1 からの追加分）
v1（セリフプール即答）に加えて、次の3点を入れました。

1. **LLM を使わずに全部を音声にできる**：環境変数 `LLM_OFF=1` を付けると、`/api/mood` と `/api/chatter` は Ollama を一切呼びません。
   プールの文、プールが使えないときは既存の固定文（気分の say/reason、`CHATTER_FALLBACKS`、`best_point_fallback` など）で返します。
2. **プールの文と固定文は事前合成 wav で鳴らす**：気分の返事とひとりごとを、bridge の `/speak`（その場で合成）ではなく
   `/announce`（アナウンスのキャッシュにある wav を再生）で鳴らします。wav が無い文はその場で合成して鳴るので、音が欠けることはありません。
3. **待ち文にも音声が付く**：気分ボタンを押したときの「ちょっとまってね。いまのおすすめを考えてるよ。」は、これまで吹き出しに出るだけでした。
   今回から事前合成の wav が鳴り、そのあとに気分の返事の wav が続きます。

変えていないもの：エンドポイント（`/api/play` の kind に `waiting` が1つ増えただけ）、応答JSONの形とキー（`say`/`reason`/`point`/`llm_ms`/`speak_ok` など）、既存の固定文。
`speak_ok` には、`/announce` で鳴らした場合は bridge が受け付けたかどうかが入ります。

**対象外**：`/api/talk`（マイク会話）と `/api/point` はこれまでどおり LLM を使います。`LLM_OFF=1` でも変わりません。
`/api/nudge` もこれまでどおり `/speak` です。

## 2. 同梱物
| ファイル | 内容 |
|---|---|
| `talk_server_pool2.patch` | `ipad_talk/talk_server.py` の 12/08 版に対する unified diff（v1 も含む累積、16ハンク） |
| `talk_server_patched2.py` | 上のパッチを当てたあとの全文 |
| `mood_pool.patch` | `ipad_talk/mood.html` の 12/08 版に対する unified diff（4ハンク） |
| `mood_patched.html` | 上のパッチを当てたあとの全文 |
| `reply_pool.json` / `セリフ一覧.md` | セリフプール（v1 と同じ） |
| 音声 zip（別送） | 事前合成した wav 955本 |

## 3. 音声ファイル（955本）の置き場所と、必ず設定する環境変数
- 別送の zip を展開して、中の `*.wav` を Jetson の **`~/.nokosahen_announce_cache/`** にそのまま置いてください（サブフォルダは作らない）。
  ファイル名は voice_bridge のキャッシュキー（`sha256([文言, タグ])` の先頭32文字）です。名前を変えると当たりません。
- **重要**：bridge のアナウンスキャッシュは上限が**既定64件**です。新しい wav を1本でも保存すると、上限を超えた古いものから消されます。
  955本を置いたまま既定のままだと、最初の合成のタイミングで大半が消えます。**voice_bridge の起動環境に次の2つを必ず設定してください**：
  ```sh
  VOICE_ANNOUNCE_CACHE_MAX=2000
  VOICE_ANNOUNCE_CACHE_MAX_MB=600
  ```
  （systemd なら `Environment=` に追加して `daemon-reload` → bridge を再起動。設定したかは bridge の `/announce_state` の `cache` で確認できます）
- **キャッシュキーについて**：キーは「文言＋話者＋合成パラメータ＋読み辞書（`food_dict.json` の readings）」のハッシュです。
  今回の wav は 話者27・speedScale 0.85・pitchScale -0.04・intonationScale 2.0・prePhonemeLength 0.08・postPhonemeLength 0.12・読み辞書 `kana:e7d822ab` で作っています。
  bridge 側の話者・パラメータや `food_dict.json` の readings を変えるとキーが変わり、事前音声が当たらなくなります。
  その場合も**その場で合成して鳴るだけで、音は出ます**（返事が少し遅れる）。readings を直したら、音声を作り直すか、
  一度鳴らせばその場合成した wav がキャッシュに入ります。
- `/api/discard`（開始画面に戻るボタン）はこれまでどおり「おすすめは○○だよ」の wav を消します。次の `/api/prepare` で作り直されるので問題ありません。

## 4. 待ち文 → 返事の順番（設計判断）
**方式：ページ（mood.html）が待ち文をすぐ鳴らし、その受付を待ってから `/api/mood` を呼ぶ。返事の順番待ちは bridge のアナウンスの列に任せる。**

`announce_engine.py` を読んで確認した挙動：
- 1回再生（`/announce`）は、1本のワーカーが**届いた順に1本ずつ**鳴らします。再生中は次を始めないので、2本が重なることはありません。
- `urgent=true` は「`/speak` の発話が終わるのを待たない」という意味だけで、先に並んでいるアナウンスを追い越したり止めたりはしません。
- 同じ `id` の待ちは最新の1本だけ残ります。→ 待ち文は `mood_waiting`、返事は `mood_reply`、ひとりごとは `mood_chatter` と別の id にしました。
- 待ちが20秒（`ONCE_MAX_WAIT_SEC`）を超えると捨てられます。待ち文は約4.8秒なので、返事が捨てられることはありません。
- `cached_only=true` で wav が無いときは、黙って捨てられます（待ち文はこちら＝既存の `/api/play` と同じ）。返事は `cached_only=false` なので必ず鳴ります。

このため、**`/announce` の受付さえ「待ち文 → 返事」の順になっていれば、返事は待ち文が鳴り終わった直後に鳴り、重ならず、どちらも欠けません**。
ページで `/api/play {kind:"waiting"}` と `/api/mood` を同時に投げると、プール即答の `/api/mood` の方が先に bridge に届くことがあるので、
ページは `/api/play` の応答（＝bridge が受け付けた）を待ってから `/api/mood` を呼びます（増える待ちはローカルの往復1回分だけ）。
サーバ側でスリープして遅らせる方式は、待ち文の実際の長さが分からず見積もり頼みになるので、プールの経路では採りませんでした。

補足：
- **LLM で生成した返事（`MOOD_POOL=0` かつ `LLM_OFF=0` のとき）だけは `/speak` で鳴らす**ので、bridge の列に並びません。
  この場合はサーバが、待ち文の鳴り終わりの見積もり（最大8秒）まで待ってから `/speak` します（`_speak_ok(after_announce=True)`）。
- ページは待ち文が鳴っているあいだ（`WAITING_HOLD_MS` = 4800ms、待ち文の wav の長さ）は「考え中」の顔と吹き出しのままにして、
  その後に返事の吹き出しとメニュー画面に切り替えます（返事の wav が鳴り始めるのと同じ頃）。待ち文の再生を頼めなかったとき・ミュートのときは待ちません。
  待ち文の文言や話速を変えたら、この値も合わせてください。
- 返事・ひとりごとの「鳴り終わり見積もり」は、先に並んでいるアナウンスの見積もりの後ろに足します。また `/api/playback` は bridge の
  `/announce_state` の `pending_once`（並んでいる1回再生）も見るようにしました。これで、返事の前にひとりごとが割り込むことはありません。

## 5. どの文が何で鳴るか
| 文 | 鳴らし方 |
|---|---|
| あいさつ・お礼・タップ・自己紹介・おすすめ・**待ち文** | `/api/play` → `/announce`（`cached_only=true`、wav が無ければ鳴らない＝従来どおり） |
| 気分の返事（プール・固定文） | `/api/mood` の中で `/announce`（id `mood_reply`、`cached_only=false`, `urgent=true`） |
| 気分の返事（LLM 生成） | 従来どおり `/speak`（待ち文の終わりまで待ってから） |
| ひとりごと（プール・固定文） | ページが `/api/say` → サーバが `/announce`（id `mood_chatter`、`cached_only=false`, `urgent=true`） |
| ひとりごと（LLM 生成）、その他 `/api/say` の文 | 従来どおり `/speak` |

`/api/say` は「直近に `/api/chatter` が返したプール・固定文（最大32本を記憶）」と同じ文のときだけ `/announce` にします。
LLM の生成文をアナウンスのキャッシュに入れない（キャッシュを生成文で埋めない）ためです。

## 6. 音量の注意
`/announce` の経路は bridge の **announce_volume（既定 3.5）** で鳴ります。これまでの `/speak` の **speech_volume（既定 5.0）** より
小さく聞こえる可能性があります。コードでは音量を変えていません。気になる場合は bridge の **`/voice_levels`** で announce の音量を上げてください。

## 7. 環境変数（talk_server）
| 変数 | 既定 | 意味 |
|---|---|---|
| `LLM_OFF` | `0` | `1` で `/api/mood`・`/api/chatter` は Ollama を一切呼ばない |
| `MOOD_POOL` | `1` | `0` で `/api/mood` のプールを使わない |
| `CHATTER_POOL` | `1` | `0` で `/api/chatter` のプールを使わない |
| `REPLY_POOL_PATH` | talk_server.py の隣の `reply_pool.json` | プールの場所 |

組み合わせ（`/api/mood` は `MOOD_POOL`、`/api/chatter` は `CHATTER_POOL` で読み替え）：
| `LLM_OFF` | `*_POOL` | 返事の出どころ | 鳴らし方 | LLM |
|---|---|---|---|---|
| 1 | 1 | プール → 使えなければ固定文 | 全部 `/announce` | 呼ばない |
| 1 | 0 | 固定文のみ | 全部 `/announce` | 呼ばない |
| 0 | 1（既定） | プール → 使えなければ LLM 生成 → 固定文 | プール・固定文は `/announce`、生成文は `/speak` | プールが使えないときだけ |
| 0 | 0 | LLM 生成 → 固定文（12/08 版と同じ） | 固定文は `/announce`、生成文は `/speak` | 呼ぶ |

「LLM で全く生成しない・全部音声」の版は **`LLM_OFF=1`（プールは既定のまま）** です。

## 8. 適用方法
### A. ブランチ `reply-pool-20261211`（v1 が入っている）に追加コミットする場合
このブランチの `ipad_talk/talk_server.py` は v1 適用済み（`talk_server_patched.py` とバイト一致を確認済み）です。
```sh
cd <リポジトリのルート>
git checkout reply-pool-20261211
# talk_server.py: v1 を外して v2（累積）を当てる。全文差し替えでも同じ結果
git apply -R ipad_talk/talk_server_pool.patch
git apply /path/to/talk_server_pool2.patch          # または: cp /path/to/talk_server_patched2.py ipad_talk/talk_server.py
# mood.html: 12/08 版のままなので、そのまま当たる
git apply --check /path/to/mood_pool.patch && git apply /path/to/mood_pool.patch
cp /path/to/talk_server_pool2.patch /path/to/mood_pool.patch ipad_talk/
python3 -m py_compile ipad_talk/talk_server.py
git add ipad_talk/ && git commit -m "ipad_talk: 気分返答・ひとりごとを事前合成wavで鳴らす (LLM_OFF, 待ち文の音声化)"
```
### B. `yukun_release_20261208` に直接当てる場合
```sh
git apply --check /path/to/talk_server_pool2.patch /path/to/mood_pool.patch
git apply /path/to/talk_server_pool2.patch /path/to/mood_pool.patch
cp /path/to/reply_pool.json ipad_talk/reply_pool.json
```
`--check` で失敗したら、ブランチのファイルが 12/08 版から変わっています。その場合は `talk_server_patched2.py` / `mood_patched.html` と見比べて手で入れてください。

### Jetson への反映
1. `ipad_talk/talk_server.py`・`ipad_talk/mood.html`・`ipad_talk/reply_pool.json` を Jetson の同じ場所へ。
2. 音声 wav 955本を `~/.nokosahen_announce_cache/` へ（3章）。
3. voice_bridge の環境に `VOICE_ANNOUNCE_CACHE_MAX=2000` と `VOICE_ANNOUNCE_CACHE_MAX_MB=600` を入れて bridge を再起動（3章）。
4. talk_server を `LLM_OFF=1` 付きで再起動。iPad のページは再読み込み（mood.html が変わったため）。

## 9. 戻し方
- **LLM を使う動きに戻す**：`LLM_OFF=0`（または外す）で talk_server を再起動。
- **v1 以前（12/08 版と同じ文の出し方）に戻す**：`LLM_OFF=0 MOOD_POOL=0 CHATTER_POOL=0`。
  ただしこのコードのままだと、固定文（フォールバック）は `/announce` で鳴ります。完全に 12/08 版の鳴らし方に戻すならコードごと戻してください。
- **コードごと戻す**：`git apply -R talk_server_pool2.patch mood_pool.patch`（またはコミットを revert）。
  mood.html だけ戻すと待ち文の音が鳴らなくなるだけで、サーバとの組み合わせは壊れません（`waiting` を呼ばないだけ）。

## 10. 動作確認（Jetson 上、既定ポート 8200。どれも実際に鳴ります）
```sh
# 0) 事前合成（待ち文を含む8文）。日付なしモードなら本文は {}
curl -s -X POST http://127.0.0.1:8200/api/prepare -H 'Content-Type: application/json' -d '{}'
curl -s http://127.0.0.1:8200/api/prepare/status            # ready が true になるまで

# 1) 待ち文: {"ok": true, "text": "ちょっとまってね。…", "muted": false}
curl -s -X POST http://127.0.0.1:8200/api/play -H 'Content-Type: application/json' -d '{"kind":"waiting"}'

# 2) 待ち文 → 気分の返事（続けて打つ。待ち文が鳴り終わってから返事が鳴ること・重ならないこと）
curl -s -X POST http://127.0.0.1:8200/api/play -H 'Content-Type: application/json' -d '{"kind":"waiting"}'; \
curl -s -X POST http://127.0.0.1:8200/api/mood -H 'Content-Type: application/json' -d '{"mood":"calm"}'
#    → llm_ms 0、speak_ok true。日付モード: -d '{"mood":"happy","date":"2026-06-10"}'

# 3) ひとりごと: /api/chatter で文をもらい、その文を /api/say で鳴らす
T=$(curl -s -X POST http://127.0.0.1:8200/api/chatter -H 'Content-Type: application/json' -d '{"screen":"mood"}' \
    | python3 -c 'import sys,json;print(json.load(sys.stdin)["text"])')
echo "$T"
python3 -c 'import json,sys;print(json.dumps({"text":sys.argv[1]},ensure_ascii=False))' "$T" \
  | curl -s -X POST http://127.0.0.1:8200/api/say -H 'Content-Type: application/json' --data-binary @-
```
ログで経路を確認できます：
- `play: kind=waiting ... muted=False`
- `mood: ... llm_ms=0 pool=1 llm_off=1` と `mood: audio=announce id=mood_reply ok=True muted=False`
- `chatter: ... fallback=False llm_ms=0 pool=1 llm_off=1` と `say: text=... audio=announce pool=1`
- LLM 経路のときは `mood: audio=speak` / `say: text=... audio=speak`。

事前音声が当たっているかは bridge 側で確認できます：`/announce_state` の `cache` の `hits` が増え、`synth_count` が増えなければ全部キャッシュから鳴っています。
`synth_count` が増えるなら、その文はその場合成です（3章のキーの話を確認）。

## 11. 変更箇所（talk_server.py、v1 からの追加分）
- docstring：`LLM_OFF` の説明。
- 定数：`WAITING_TEXT`、`MOOD_REPLY_ANNOUNCE_ID="mood_reply"`、`CHATTER_ANNOUNCE_ID="mood_chatter"`、`ANNOUNCE_QUIET_WAIT_MAX_SEC=8.0`、`LLM_OFF`。
- `announce_state_busy`：見るキーに `pending_once` を追加（bridge の実際のキー）。
- `mark_announce_started(text, queued=False)`：`queued=True` なら見積もりを後ろに足す。`announce_estimated_remaining()` を追加。
- 新規：`announce_line()`（`/announce` を cached_only=false・urgent=true で頼む）、`wait_announce_quiet()`、`remember_fixed_chatter()` / `is_fixed_chatter()`。
- `_speak_ok`：`announce_id` / `after_announce` 引数を追加（既定は従来どおり `/speak`。`/api/nudge` は変更なし）。
- `_handle_mood` / `_handle_mood_day`：`LLM_OFF` なら生成を飛ばして固定文へ。プール・固定文は `/announce`、生成文は待ってから `/speak`。ログに `llm_off=`。
- `_handle_prepare`：bridge に頼む文に `WAITING_TEXT` を追加（計8文＝bridge の上限ちょうど。応答の `texts` は変えていない）。
- `_handle_play`：kind `waiting`。
- `_handle_chatter`：`LLM_OFF` なら生成しない。返した固定文を記憶。
- `_handle_say`：記憶したひとりごとの文なら `/announce`、それ以外は `/speak`。

mood.html：定数 `WAITING_TEXT` / `WAITING_HOLD_MS` と、`openMenu()` の中（待ち文を `/api/play` で鳴らして受付を待つ → `/api/mood` → 待ち文の長さまで「考え中」のまま）。

## 12. こちらで行った検証
- 原本（`talk_server_original.py` / `mood_original.html` / `announce_engine_reference.py`）は実行・importしていません（読んだだけ）。
- パッチ：原本のコピーに `git apply --check` / `git apply` と `patch` で当て、`talk_server_patched2.py`・`mood_patched.html` とバイト一致。
  `git apply -R` で原本に戻ることも確認。v1 適用済み（= ブランチ `reply-pool-20261211` の talk_server.py）から `-R v1` → `v2` でも一致。
- `python3 -m py_compile talk_server_patched2.py`：OK。
- サーバのスタブ試験（31項目すべてOK）：`post_json`（bridge）と Ollama を差し替え、実際の HTTP で叩いて確認。
  waiting の再生内容、応答キーが変わらないこと、プールの返事・ひとりごとが `/announce`（id・cached_only=false・urgent）で、待ち文の後ろに並ぶこと、
  LLM 経路は `/speak` で待ち文の見積もり分待つこと、`LLM_OFF=1` ではプール有無・スイッチの組み合わせに関わらず Ollama が0回、
  `/api/prepare` が8文で待ち文を含むこと、bridge 停止時は `speak_ok=false`（応答は200のまま）、など。
- mood.html：スクリプトを取り出して `node --check`（OK）。`openMenu()` をスタブで動かし、`/api/play`（waiting）の応答のあとに `/api/mood` が出ること、
  待ち文が鳴ったときは約4.8秒「考え中」のまま、再生を頼めなかった・ミュートのときは待たないことを確認。
- **未検証**：実機（Jetson・voice_bridge・Ollama）での通し動作。特に、事前合成 wav のキーが bridge のタグと一致して当たるか（10章の `hits` / `synth_count`）、
  announce の音量、待ち文と返事の間の聞こえ方。

## 13. 申し送り
- `idle_callout`（呼びかけ18本）は wav は作ってありますが、talk_server からはまだ使っていません（v1 の README の案のとおり、使うなら小さな口を足してください）。
- `/api/point` の文（おすすめポイント）は鳴らしていないので音声化の対象外です（画面表示のみ）。
- 待ち文を変える場合は、`talk_server.py` の `WAITING_TEXT`・`mood.html` の `WAITING_TEXT` と `WAITING_HOLD_MS`・音声の作り直しの3か所を揃えてください。
