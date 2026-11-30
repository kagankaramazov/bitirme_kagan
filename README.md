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

## Gösterim akışı

1. Senaryo sürücüsü robot Gazebo'da hazır olduğunda `/store/guide` ROS 2 servisini çağırır. Robot müşteriyi karşılar ve dizüstü bilgisayar reyonunun yolunu tarif eder.
2. Sürücü, tarif seslendirilirken `/store/barge_in` üzerinden aksesuar sorusunu gönderir. Robot konuşmayı keser, soruya cevap verir ve yarıda kalan tarifi yeniden başlatır.
3. Robot hareket ederken aynı olay ikinci kez gönderilir. Robot durur, cevap verir ve ilerlediği ara hedeften rotasına devam eder.
4. Robot reyonun önünde durur ve varışı bildirir. Senaryo sürücüsü robotun gerçek simülasyon konumunu, kesinti sırasındaki hareketini ve dur komutunun gecikmesini kontrol eder.

Vize demosunda mağaza rotası üç sabit ara hedefle tanımlıdır. Müşteri soruları ses algılama katmanının ROS 2 girişinde bir test sürücüsüyle temsil edilir. Bu sürücünün ölçtüğü gecikme, ROS 2'ye gelen kesinti olayı ile ilk dur komutu arasındadır. ROS 2 arayüzleri, algılama bileşenleri bağlandığında aynı görev akışını tetikleyebilir.

## ROS 2 arayüzleri

| Arayüz | İşlev |
|---|---|
| `/store/guide` | `std_srvs/srv/Trigger` ile bir reyon rehberliği başlatır. |
| `/store/barge_in` | `std_msgs/msg/String` ile kesinti iletir. Örnek ürün grubu `aksesuar`. |
| `/store/status` ve `/store/speech` | Görev olayları ve seslendirilecek Türkçe metin. Boş seslendirme mesajı çalmayı durdurur. |
| `/cmd_vel` ve `/odom` | Gazebo diferansiyel sürüş köprüsünde hız komutu ve tekerlek odometrisi. |
| `/store/ground_truth` | Test sürücüsünün denetlediği Gazebo model konumu. |

Davranış ağacında kesinti dalı önceliklidir. Tamamlanan konuşma adımları ve etkin ara hedef görev yöneticisinde saklanır. Yeni bir gösterim için simülasyon temiz başlangıç konumundan tekrar açılır.
