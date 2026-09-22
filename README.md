# 26NrobosaleB

26年高専ロボコンサレジオBチームプログラム

pioarduino IDE を使用して開発・ビルドを行う。

---

## 構成概要

各環境は `platformio.ini` の `build_src_filter` で対応するソースコードが割り振られる。
---

## 開発環境・ビルド手順

### 必要ツール
- [VS Code](https://code.visualstudio.com/)
- [pioarduino IDE 拡張機能](https://marketplace.visualstudio.com/items?itemName=pioarduino.pioarduino-ide)
- [ESP Crash Decoder 拡張機能](https://marketplace.visualstudio.com/items?itemName=Jason2866.esp-decoder)

### ビルド方法
1. VS Code 左側の PlatformIO アイコンをクリック。
2. **Project Tasks** からビルドしたい環境（例: `Controller_LAN` や `Mekanamu_CAN`）を選択。
3. **Build** をクリックしてコンパイル。


## トラブルシューティング（Windows環境）

### 初回ビルド時に `FileNotFoundError`（パス長超過）で失敗する場合
ESP32 Arduino 3.x の展開時に Windows の 260 文字パス制限に抵触することがある。

- **解決策**: 管理者権限の PowerShell で以下を実行し、PCを再起動する。
  ```powershell
  New-ItemProperty -Path "HKLM:\SYSTEM\CurrentControlSet\Control\FileSystem" -Name "LongPathsEnabled" -Value 1 -PropertyType DWORD -Force
  ```
- 詳細は [PlatformIO公式ドキュメント（Long Path Limit）](https://docs.platformio.org/en/latest/faq/troubleshooting.html#long-path-limit) を参照。
