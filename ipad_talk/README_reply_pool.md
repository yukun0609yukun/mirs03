# 気分返答・ひとりごとの事前生成プール化パッチ（yukun向け適用手順）

作成: 2026-12-11 ／ 対象: `yukun_release_20261208` ブランチの `ipad_talk/talk_server.py`

## 1. 目的
八塚さんから「会話のテンポが悪い」と指摘がありました。気分ボタンの返答（`/api/mood`）と待機中のひとりごと（`/api/chatter`）は、
いまはその場で qwen2.5:7b に生成させているので、返答まで数秒かかります。
このパッチを当てると、**事前に用意したセリフプール（`reply_pool.json`）から選んで即答**するようになります（`llm_ms=0`）。
LLM生成はフォールバックとして残してあり、環境変数ひとつで従来の動作に戻せます。

- エンドポイント、応答JSONのキー、既存の固定文（GREETING_TEXT など）は変えていません。ページ側（mood.html など）の変更もありません。
- 変わるのは `say` / `reason` / `point` / `text` の文面の出どころだけです。

## 2. 同梱物
| ファイル | 内容 |
|---|---|
| `talk_server_pool.patch` | `ipad_talk/talk_server.py` に対する unified diff（a/ b/ 形式、5ハンク） |
| `talk_server_patched.py` | パッチ適用後の全文（検収用。手作業で差し替える場合にも使えます） |
| `reply_pool.json` | セリフプール（97本） |
| `セリフ一覧.md` | プールの全セリフ（八塚さんの確認用） |

## 3. 適用方法

### A. git apply（推奨）
```sh
cd <リポジトリのルート>
git checkout yukun_release_20261208
git apply --check /path/to/talk_server_pool.patch   # 当たるか確認（何も出なければOK）
git apply /path/to/talk_server_pool.patch
cp /path/to/reply_pool.json ipad_talk/reply_pool.json
python3 -m py_compile ipad_talk/talk_server.py
```
`--check` で失敗したら、ブランチの talk_server.py が 12/08 版から変わっています。その場合は B の手作業で入れてください。

### B. 手作業
差分は5か所です（行番号は原本のもの）。

1. **冒頭のdocstring（21行付近）**：環境変数の説明に `REPLY_POOL_PATH` / `MOOD_POOL` / `CHATTER_POOL` の3行を足す（説明だけ）。
2. **`def log(msg)` の直後（371行付近）**：`# ---- 事前生成のセリフプール` から `pool_chatter_text()` までのブロック（約120行）をそのまま追加。
   `talk_server_patched.py` の 375〜495 行がそのブロックです。
3. **`_handle_mood`（1313行付近）**：生成の部分を `if pooled: ... else: <従来の生成とフォールバック>` で囲む。末尾のログに `pool=` を足す。
4. **`_handle_mood_day`（1364行付近）**：同じく、先に `pool_day_slot()` でスロットを決めて `pool_day_mood_reply()` を試し、
   駄目なら従来の流れ（`else:` の中に従来コードをそのまま1段インデント）。ログに `pool=` を足す。
5. **`_handle_chatter`（1681行付近）**：`text = None` の代わりに `pool_chatter_text()` を試し、取れなかったときだけ従来の Ollama 生成。ログに `pool=` を足す。

いちばん確実なのは、ブランチの talk_server.py が 12/08 版のままなら `talk_server_patched.py` をそのまま `ipad_talk/talk_server.py` に上書きする方法です。

### Jetson への反映
`ipad_talk/talk_server.py` と `ipad_talk/reply_pool.json` を Jetson の同じフォルダに置いて、talk_server を再起動してください。
プールの読み込み自体は再起動不要です（mtime を見て読み直すので、セリフの差し替えは JSON の上書きだけで反映されます）。

## 4. 環境変数
| 変数 | 既定 | 意味 |
|---|---|---|
| `REPLY_POOL_PATH` | talk_server.py と同じフォルダの `reply_pool.json` | プールの場所 |
| `MOOD_POOL` | `1` | `0`（または false/off/no）で `/api/mood` を従来のLLM生成に戻す |
| `CHATTER_POOL` | `1` | `0` で `/api/chatter` を従来のLLM生成に戻す |

プールのファイルが無い・JSONが壊れている・該当カテゴリが空の場合も、例外にはならず**自動的に従来のLLM生成に進みます**（ログに `pool: ... using LLM generation`）。

## 5. 戻し方
- **すぐ戻す（コードはそのまま）**：`MOOD_POOL=0 CHATTER_POOL=0` を付けて talk_server を再起動。または `reply_pool.json` をどけるだけでも従来動作になります（再起動不要）。
- **コードごと戻す**：`git apply -R /path/to/talk_server_pool.patch`（または `git checkout -- ipad_talk/talk_server.py`）。

## 6. 動作確認（curl）
Jetson 上で（既定ポート 8200）：
```sh
# 気分ボタン（日付なし）: llm_ms が 0、say に meal のメニュー名が入っていること
curl -s -X POST http://127.0.0.1:8200/api/mood -H 'Content-Type: application/json' -d '{"mood":"calm"}'

# 気分ボタン（日付モード）: point に {value} の実際の値（例 26.2g）が入っていること。date は menu.json にある日付に置き換える（手元の menu.json では 2026-06-08〜12）
curl -s -X POST http://127.0.0.1:8200/api/mood -H 'Content-Type: application/json' -d '{"mood":"happy","date":"2026-06-08"}'

# ひとりごと: fallback が false、llm_ms が 0
curl -s -X POST http://127.0.0.1:8200/api/chatter -H 'Content-Type: application/json' -d '{"screen":"mood"}'
curl -s -X POST http://127.0.0.1:8200/api/chatter -H 'Content-Type: application/json' -d '{"screen":"meal"}'
```
注意：`/api/mood` は実際に voice_bridge で発声します。受付が無効（`TALK_ACCEPT=0`）だと 503 になります。

ログの確認：`mood: ... pool=1`、`chatter: ... fallback=False llm_ms=0 pool=1` が出ていればプールが使われています。
`pool=0` なら従来生成です（スイッチ・ファイルの場所を確認）。

## 7. 挙動の詳細と注意点
- **日付なし `/api/mood`**：おすすめメニューの決め方は従来どおり（気分の既定メニュー、売り切れなら `live.pick_slot` で別の品）。
  `say` は `mood_say[気分]` から、`reason` は `point.none` から選びます（日付なしでは栄養値が無いため比較しない文）。
- **日付モード `/api/mood`**：シナリオ固定（`current_scenario_slot()`、売り切れなら解除）があればそのスロット。
  無ければ **気分の既定メニュー → `DEFAULT_SLOT_MEALS` の逆引きでスロットを決める**（happy/unsure→A、calm→B、change→C）。
  従来はLLMがその日の3品から選んでいたので、**日付モードでは「気分→A/B/C」の対応が固定**になります。
  `point` は `_menu_strength_key()` で決まった強み（protein/salt/kcal）の文に `menu_strength()` の値を入れます。強みが無ければ `point.none`。
- **`/api/chatter`**：テーマの決め方（ランダム、steer はシナリオ時のみ）は従来どおり。`{name}` 入りの文は meal があるときだけ選ばれます。
- **連続回避**：カテゴリごとに直前の文を覚えて、候補が2本以上あれば同じ文を続けません（メモリ内のみ）。
- **プールの検証**：`{name}` 必須のカテゴリで `{name}` が無い文、知らないプレースホルダ（`{foo}` など）を含む文、文字列でない要素は自動で飛ばします。
- **発声の待ち時間**：短くなるのはLLM生成の数秒分です。voice_bridge の音声合成（`/speak`）の時間は残ります。
  さらに詰めるなら、プールの文は固定なので `/announce_prepare` で事前合成しておく方式にできます（今回は未対応）。
- **`idle_callout`（18本）は今回 talk_server からは使っていません**。将来の使い方の案：
  ページ側で一定時間だれも操作していないときに、サーバに `POST /api/idle` のような口を作って `pool_pick("idle_callout"…)` で1本返し、
  ページが `/api/say` で発声する。`{name}` 入りの文はおすすめスロットのメニュー名で置き換える。
  （`pool_pick` は section 直下がリストの形には対応していないので、`idle_callout` を使うときは小さな分岐を足してください。）
- セリフの差し替えは `reply_pool.json` の編集だけで済みます。`{name}`・`{value}` の書き方と、「余っている」等の表現を使わないルールは `セリフ一覧.md` 冒頭と BRIEF を参照。

## 8. こちらで行った検証
- 原本（talk_server_original.py）は実行・importしていません。
- パッチが原本に当たること：原本のコピーに `git apply --check` / `git apply` と `patch` の両方で当て、結果が `talk_server_patched.py` とバイト一致することを確認。
- `python3 -m py_compile talk_server_patched.py`：OK（構文確認のみ）。
- 追加したプール部分だけを ast で取り出し、スタブ（menu_sync・メニュー・強み判定を差し替え）で検証：
  JSONの本数・プレースホルダ・禁止語・文字数（長いメニュー名で置換しても最大42文字）、ファイル無し／壊れ／配列のときの空プール扱い、
  mtime変更での読み直し、連続回避（300回連続で同じ文なし）、`{name}`/`{value}` の置換、日付モードのスロット決定（シナリオ優先・売り切れ回避）と強み別ポイント。
- **未検証**：実機（Jetson・voice_bridge・Ollama・menu_sync 実物）での通し動作。上の curl で確認をお願いします。
