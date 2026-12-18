# wav専用版（2026-12-18）

実証実験向けに、AI生成版とwav再生版を完全に分けるための変更です。
対象は `ipad_talk/talk_server.py` と `ipad_talk/mood.html` の2ファイルだけです。

## 使い方

- 既定で wav専用版として起動します（環境変数は不要）。
- AI生成版に戻すときだけ `NOKOSAHEN_MODE=llm` を付けて起動してください。
- wav専用版では Ollama を一切呼ばないので、Ollama は止めて構いません。
  （/api/mood・/api/chatter・/api/point・/api/talk すべて固定文／プール文のみ）
- 個別スイッチ MOOD_POOL / CHATTER_POOL / LLM_OFF は llm モードでのみ効きます。
  wav モードでは強制的に「プール即答・生成なし」になります。

## 変更点

1. 待ち文の廃止（mood.html）
   - 気分ボタンを押した直後の「ちょっとまってね。いまのおすすめを考えてるよ。」の
     再生と、約4.8秒（WAITING_HOLD_MS）の考え中ホールドを削除しました。
   - 返事はプールから即答なので、押したらすぐ返事のwavが鳴ります。
   - 待ち文はAI生成の待ち時間を埋めるためのもので、wav版には不要でした。

2. モード分離（talk_server.py）
   - `NOKOSAHEN_MODE=wav`（既定）: プール即答＋固定文のみ。Ollama呼び出しゼロ。
   - `/api/point` は栄養計算からの固定文（best_point_fallback）を返します。
   - `/api/talk`（自由会話）は固定のフォールバック文だけを鳴らします。
   - `NOKOSAHEN_MODE=llm`: 従来どおりAI生成（個別スイッチも従来どおり）。

## ラズパイが落ちて音が出ない件について

- wav専用版では重い処理（Ollama生成・その場の音声合成）が無くなり、
  やることは事前生成wavの再生だけになります。負荷起因の停止は減るはずです。
- それでも落ちる場合に備え、音声プロセス（voice_bridge / talk_server）を
  systemd 等で自動再起動（Restart=always）にしておくと、無音のまま放置されません。
- 次に落ちたら、再起動前にログの末尾と `dmesg`（OOM / under-voltage の有無）を
  確認できると、電源・メモリ・プロセスのどれか切り分けられます。
- 事前生成wavが当たっているかは bridge の /announce_state で
  hits と synth_count を確認してください。synth が増えている場合は
  メニュー名・speedScale の不一致でその場合成に落ちています
  （牛肉のゴマだれ焼き肉版は speedScale 1.02、フォルダ audio_cache_gomadare）。
