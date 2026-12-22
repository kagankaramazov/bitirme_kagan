# Mağaza servis robotu vize prototipi

Gazebo Harmonic mağazasında çalışan ROS 2 Jazzy mobil robotu. C++ ve BehaviorTree.CPP, müşteriyi karşılama, reyon tarifi, reyona hareket ve söz kesme sonrası göreve dönme akışını yönetir. Yanıtlar yerel eSpeak NG ile seslendirilir.

## Windows ve Docker Desktop

Proje dizininde PowerShell'den çalıştırın.

```powershell
docker build -t bitirme-vize:local .
New-Item -ItemType Directory -Force artifacts | Out-Null
docker run --rm --shm-size=512m --mount "type=bind,source=$($PWD.Path)\artifacts,destination=/artifacts" bitirme-vize:local
```

Konteyner, Gazebo penceresini sanal bir ekranda açar. Başarılı senaryonun sesli ekran kaydı `artifacts/vize-prototipi.mp4`, olay sırası ve ölçümleri `artifacts/scenario.txt` dosyasına yazılır. Görüntüsüz doğrulama için son komutta imaj adından sonra `bash scripts/record_demo.sh --headless` eklenebilir.

## Windows mikrofonuyla canlı kesinti

Windows mikrofonu yerel Faster Whisper ile Türkçe çözümlenir. “Pardon, aksesuar reyonu nerede?” sorusu algılanınca Docker üzerinden `/store/barge_in` olayı gider. Robotun Türkçe seslendirmesi hem Windows çıkışında duyulur hem Gazebo videosuna kaydedilir. Kulaklık, robot sesinin mikrofona geri dönmesini azaltır.

PowerShell'de, `$model` değerini yerel Faster Whisper model klasörüne ayarlayıp çalıştırın.

```powershell
py -3.12 -m venv .venv
& .venv\Scripts\python.exe -m pip install -r requirements-microphone.txt
docker build -t bitirme-mikrofon:local .
& .venv\Scripts\python.exe -X utf8 -m sounddevice
& .venv\Scripts\python.exe -X utf8 scripts/live_demo.py --model $model --wait
```

`--model` yolu `model.bin` içeren bir CTranslate2 model klasörüdür. CUDA çalışma zamanının DLL'leri Windows `PATH`'inde bulunuyorsa daha kısa gecikme için `--device cuda` eklenebilir. `--input N` ile mikrofon değiştirilebilir. Enter'a bastıktan sonra soruyu bir kez robot tarif verirken, bir kez robot hareket ederken söyleyin. Çıktıda iki cevap, yeniden başlayan tarif ve hareketin aynı ara hedeften sürmesi doğrulanır. Video, ROS olay günlüğü ve tanınan metin `artifacts/gazebo_mikrofon_*` altında tutulur. Mikrofonun ham sesi dosyaya yazılmaz.

Donanımsız doğrulama için `--replay soru.wav --mute` kullanılabilir. WAV dosyası 16 kHz, mono ve 16 bit PCM olmalıdır.

## Gösterim akışı

1. Senaryo sürücüsü robot Gazebo'da hazır olduğunda `/store/guide` ROS 2 servisini çağırır. Robot müşteriyi karşılar ve dizüstü bilgisayar reyonunun yolunu tarif eder.
2. Sürücü, tarif seslendirilirken `/store/barge_in` üzerinden aksesuar sorusunu gönderir. Robot konuşmayı keser, soruya cevap verir ve yarıda kalan tarifi yeniden başlatır.
3. Robot hareket ederken aynı olay ikinci kez gönderilir. Robot durur, cevap verir ve ilerlediği ara hedeften rotasına devam eder.
4. Müşteri ikinci koridorda robotun önüne çıkar. Robot yaklaşırken yavaşlar, müşteri yolu kapatınca durur ve yol açılınca aynı ara hedefe doğru ilerler.
5. Robot reyonun önünde durur ve varışı bildirir. Senaryo sürücüsü Gazebo konumundan müşteriye en yakın merkez mesafesini, beklerken konum değişimini ve varışı doğrular. Gündelik hız, yavaşlama ve durma komutları ROS 2 üzerinden kaydedilir.

Vize demosunda mağaza rotası üç sabit ara hedefle tanımlıdır. Müşteri soruları ses algılama katmanının ROS 2 girişinde bir test sürücüsüyle temsil edilir. Bu sürücünün ölçtüğü gecikme, ROS 2'ye gelen kesinti olayı ile ilk dur komutu arasındadır. ROS 2 arayüzleri, algılama bileşenleri bağlandığında aynı görev akışını tetikleyebilir.

Yol verme, robotun ve müşterinin Gazebo konumlarına bakar. İlerleme koridorundaki müşteri 1,8 m mesafeye girince hız sınırı düşer, 0,95 m önde durma komutu verilir. Robot tekrar hareket etmeden önce ek açıklık bekler. Bu mesafeler robotun ileri ekseninde model merkezlerinden hesaplanır. Senaryo, müşteriyi Gazebo'nun konum servisiyle adım adım hareket ettirir.

## ROS 2 arayüzleri

| Arayüz | İşlev |
|---|---|
| `/store/guide` | `std_srvs/srv/Trigger` ile bir reyon rehberliği başlatır. |
| `/store/barge_in` | `std_msgs/msg/String` ile kesinti iletir. Örnek ürün grubu `aksesuar`. |
| `/store/status` ve `/store/speech` | Görev olayları ve seslendirilecek Türkçe metin. Boş seslendirme mesajı çalmayı durdurur. |
| `/cmd_vel` ve `/odom` | Gazebo diferansiyel sürüş köprüsünde hız komutu ve tekerlek odometrisi. |
| `/store/ground_truth` | Test sürücüsünün denetlediği Gazebo model konumu. |
| `/store/customer_pose` | Robotun yol verme kararında kullandığı Gazebo müşteri konumu. |
| `/world/electronics_store/set_pose` | Senaryo sürücüsünün müşteriyi hareket ettirmek için kullandığı Gazebo servisi. |

Davranış ağacında kesinti dalı önceliklidir. Tamamlanan konuşma adımları ve etkin ara hedef görev yöneticisinde saklanır. Yeni bir gösterim için simülasyon temiz başlangıç konumundan tekrar açılır.
