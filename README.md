# Smart Robot

Smart Robot, ROS 2 Humble tabanli mobil robot simülasyonu uzerine kurulan
akilli komut ve otonom navigasyon projesidir.

Projenin ana hedefi, robota dogal dil ile verilen komutlari anlamasini ve bu
komutlari ROS 2 uzerinden robot hareketine donusturmesini saglamaktir.

Ornek hedef komut:

```text
Mavi kupu bul ve yanina git.
```

Robot bu komuttan su anlami cikarmalidir:

- Aranacak nesne: kup
- Nesne ozelligi: mavi renk
- Gorev: nesnenin yanina gitmek
- Cikti: Nav2 uzerinden uygun hedef konuma otonom ilerlemek

Ileri asamada ayni komutlar sesli olarak verilecek, sistem sesi metne
cevirip ayni komut anlama yapisina aktaracaktir.

## Mevcut Durum

Bu repo su anda bir ROS 2 simülasyon iskeleti icerir:

- Gazebo tabanli robot simülasyonu
- Diferansiyel surus robot modeli
- Lidar ve derinlik kamera tanimlari
- SLAM ile haritalama altyapisi
- Nav2 ile otonom navigasyon altyapisi
- RViz gorsellestirme dosyalari
- Engel algilandiginda robotu gecici durduran ROS 2 node'u

Not: GitHub repo adi `smart-robot`, fakat ROS 2 paket adi su anda
`mysimrobot` olarak duruyor. Bu nedenle ROS 2 launch komutlarinda simdilik
`mysimrobot` kullanilir.

## Proje Hedefi

Bu projede robotun sadece koordinat veya RViz hedefiyle degil, dogal dil
komutlariyla gorev yapmasi hedeflenmektedir.

Baslangic hedefi:

```text
Kirmizi kutuyu bul.
Mavi kupun yanina git.
Kapinin onune git.
Engelden uzak durarak hedefe git.
```

Istenen genel davranis:

1. Kullanici metin komutu verir.
2. Arka planda calisan dil modeli komutu gorev formatina cevirir.
3. Algilama sistemi sahnede istenen nesneyi veya bolgeyi bulur.
4. Nesnenin robot haritasindaki konumu hesaplanir.
5. Nav2'ye hedef pozisyon gonderilir.
6. Robot hedefe otonom olarak gider.

## Planlanan Sistem Mimarisi

```text
Kullanici komutu
      |
      v
Metin komut arayuzu
      |
      v
Dil modeli / komut yorumlayici
      |
      v
Yapisal gorev formati
      |
      v
Algilama ve hedef secimi
      |
      v
Harita / TF / kamera / lidar verisi
      |
      v
Nav2 hedef gonderici
      |
      v
Robot hareketi
```

Ornek yapisal gorev formati:

```json
{
  "action": "go_to_object",
  "object": "cube",
  "color": "blue"
}
```

Bu format, dil modelinin serbest metin cevabi yerine sistemin anlayabilecegi
karar verisi uretmesini saglar.

## Gelistirme Yol Haritasi

### Asama 1 - Metin Komutundan Gorev Cikarma

Ilk hedef, terminalden yazilan komutlari anlamlandiran basit bir ROS 2 node'u
olusturmaktir.

Bu asamada robot henuz nesneyi gercekten algilamak zorunda degildir. Once
komut su sekilde ayrilir:

- Eylem: git, bul, takip et, dur
- Nesne: kup, kutu, kapi, engel
- Ozellik: renk, konum, yakinlik

Ornek:

```text
Komut: mavi kupu bul ve yanina git
Cikti: action=go_to_object, object=cube, color=blue
```

Baslangicta bu is icin kural tabanli bir parser yazilabilir. Daha sonra ayni
arayuzun arkasina yerel veya API tabanli bir dil modeli baglanabilir.

### Asama 2 - Sabit Nesne Hedefleriyle Navigasyon

Gazebo dunyasinda belirli nesnelere sabit isimler ve koordinatlar verilir.
Komut yorumlayici, nesne adini bu koordinatlarla eslestirir.

Ornek:

```text
mavi kup -> x=2.4, y=-1.0
kapi -> x=5.0, y=0.2
```

Bu asamada amac, dogal dil komutundan Nav2 hedefine giden ilk uctan uca
akisi calistirmaktir.

### Asama 3 - Goruntu ile Nesne Algilama

Robotun kamera verisinden renk ve nesne algilamasi yapmasi hedeflenir.

Baslangic icin:

- Renk tabanli algilama
- Basit sekil veya kontur algilama
- Gazebo icindeki renkli kup/kutu nesneleri

Daha sonra:

- YOLO veya benzeri nesne algilama modeli
- Derinlik kamerasi ile 3B konum tahmini
- TF ile kamera koordinatindan harita koordinatina donusum

### Asama 4 - Nav2 Hedef Gonderici

Algilanan hedefin harita koordinati hesaplandiktan sonra Nav2 action server'a
hedef gonderen bir node yazilir.

Bu node su sorumluluklara sahip olur:

- Hedef pozisyonu almak
- Robotun hedefe ne kadar yaklasacagini belirlemek
- Nav2'ye hedef gondermek
- Gorev durumunu takip etmek
- Basarisizlik durumunda yeniden denemek veya hata raporlamak

### Asama 5 - Dil Modeli Entegrasyonu

Komut yorumlama kismi bir dil modeliyle guclendirilir.

Beklenen davranis:

- Komut dogal Turkce olabilir.
- Model sadece belirlenen JSON gorev formatinda cevap verir.
- Belirsiz komutlarda soru sorar veya hata uretir.
- Tehlikeli ya da desteklenmeyen komutlari reddeder.

Ornek:

```text
Kullanici: mavi kupun yanina git
Model:
{
  "action": "go_to_object",
  "object": "cube",
  "color": "blue"
}
```

### Asama 6 - Sesli Komut

Metin komut sistemi oturduktan sonra sesli komut eklenir.

Planlanan akis:

```text
Mikrofon
  -> konusma metne cevirme
  -> metin komut yorumlayici
  -> gorev formati
  -> hedef secimi
  -> Nav2
```

Bu asamada sistemin geri bildirim vermesi de hedeflenir:

```text
"Mavi kupu ariyorum."
"Mavi kup bulundu, yanina gidiyorum."
"Hedefe ulastim."
```

## Ilk MVP Hedefi

Ilk calisir surum tamamlandi ve artik kamera destekli navigasyon davranisi
calismaktadir. Sistem terminalden metin komut alir, komutu JSON gorev
formatina cevirir, once bilinen hedef koordinatini kullanir, hedef kamera
tarafindan goruldugunde ise depth + TF ile hesaplanan `map_point` uzerinden
Nav2 hedefini gunceller.

Desteklenen ilk hedefler:

- `mavi kup` -> `config/known_targets.yaml` icindeki `blue_cube`
- `kirmizi kup` -> `config/known_targets.yaml` icindeki `red_cube`
- `yesil kup` -> `config/known_targets.yaml` icindeki `green_cube`
- `kapi` -> orta gecit bolgesi

Beklenen davranis:

1. Gazebo ve RViz acilir.
2. Kullanici terminalden komut yazar:

   ```text
   mavi kupun yanina git
   ```

3. Komut yapisal goreve cevrilir.
4. Bilinen hedef koordinati veya kamera algilamasi kullanilarak Nav2 hedefi
   olusturulur.
5. Robot hedefe giderken kamera hedefi gorurse hedef kamera `map_point`
   konumuyla bir kez guncellenir.
6. Robot hedefe otonom gider.

Bu MVP artik sadece sabit koordinata gitmez; kamera algilamasi hedef secimini
etkiler. Dil modeli ve sesli komut katmanlari sonraki asamadir.

## Metin Komut MVP'sini Calistirma

Birinci terminalde simülasyonu baslat:

```bash
ros2 launch mysimrobot launch_sim.launch.py
```

Ikinci terminalde SLAM'i baslat. Bu adim `map` frame'ini uretir; Nav2 bundan
once baslatilirsa `frame does not exist: map` hatasi verir.

```bash
ros2 launch mysimrobot online_async_launch.py use_sim_time:=true
```

Ucuncu terminalde Nav2'yi baslat:

```bash
ros2 launch mysimrobot navigation_launch.py use_sim_time:=true
```

Dorduncu terminalde renk + depth algilama node'unu baslat:

```bash
ros2 run mysimrobot color_detector_node.py --ros-args -p use_sim_time:=true
```

Besinci terminalde hedef gonderici node'u baslat:

```bash
ros2 run mysimrobot goal_sender_node.py --ros-args -p use_sim_time:=true
```

Altinci terminalde metin komut arayuzunu baslat:

```bash
ros2 run mysimrobot text_command_node.py
```

Komut satirina ornek olarak sunlari yaz:

```text
mavi kupun yanina git
kirmizi kupu bul
yesil kupun yanina git
kapinin onune git
```

Robot aktif bir hedefe giderken hedefi iptal etmek icin:

```text
dur
```

veya:

```text
bekle
```

Komut parser'ini ROS calistirmadan hizli test etmek icin:

```bash
python3 scripts/text_command_node.py --parse-only "mavi küpü bul ve yanına git"
```

Komut yorumlayici katmanini dogrudan test etmek icin:

```bash
python3 scripts/command_interpreter.py "mavi olan nesneye yaklaş"
```

Beklenen gorev formati:

```json
{
  "action": "go_to_object",
  "object": "cube",
  "color": "blue",
  "target_id": "blue_cube"
}
```

Komut yorumlayici varsayilan olarak `rule` modda calisir. Istenirse `.env`
dosyasindaki ayarlarla `hybrid` veya `llm` moduna alinabilir; ROS tarafindaki
mesaj formati degismez.

### Dil Modeli Destekli Komut Yorumlama

Komut yorumlayici artik uc mod destekler:

- `rule`: varsayilan mod; sadece yerel kural tabanli yorumlayici calisir.
- `hybrid`: once LLM kullanmayi dener, LLM ayari yoksa veya gecersiz cevap
  gelirse kural tabanli yorumlayiciya duser.
- `llm`: sadece LLM sonucunu kullanir; LLM ayari yoksa komut hata alir ve
  ROS gorevi yayinlanmaz.

Guvenli gelistirme icin once `hybrid` modla test et:

```bash
SMART_ROBOT_COMMAND_INTERPRETER=hybrid \
python3 scripts/text_command_node.py --parse-only "mavi olan nesneye yaklaş"
```

API anahtarini terminal komutuna veya koda yazmak yerine proje kokunde `.env`
dosyasi olustur:

```bash
cp .env.example .env
```

Ollama Cloud API key kullanilacaksa `.env` dosyasindaki alanlari boyle doldur:

```bash
SMART_ROBOT_COMMAND_INTERPRETER=hybrid
SMART_ROBOT_LLM_API=ollama
SMART_ROBOT_LLM_URL=https://ollama.com/api/chat
SMART_ROBOT_LLM_MODEL=gpt-oss:120b
SMART_ROBOT_LLM_API_KEY=OLLAMA_API_KEYIN
SMART_ROBOT_LLM_TIMEOUT=20.0
```

`.env` dosyasi `.gitignore` icindedir; GitHub'a gonderilmez. Farkli bir dosya
kullanmak istersen:

```bash
export SMART_ROBOT_ENV_FILE=/tam/yol/robot.env
```

Yerel Ollama gibi bir LLM servisi kullanilacaksa `.env` icindeki OpenAI
satirlari yerine sunlar kullanilabilir:

```bash
SMART_ROBOT_COMMAND_INTERPRETER=hybrid
SMART_ROBOT_LLM_API=ollama
SMART_ROBOT_LLM_URL=http://localhost:11434/api/chat
SMART_ROBOT_LLM_MODEL=llama3.2:3b
SMART_ROBOT_LLM_API_KEY=
```

OpenAI uyumlu baska endpoint kullanilacaksa:

```bash
SMART_ROBOT_COMMAND_INTERPRETER=hybrid
SMART_ROBOT_LLM_API=openai_compatible
SMART_ROBOT_LLM_URL=https://api.openai.com/v1/chat/completions
SMART_ROBOT_LLM_MODEL=MODEL_ADIN
SMART_ROBOT_LLM_API_KEY=API_KEYIN
```

Ardindan normal metin komut node'u ayni sekilde baslatilir:

```bash
ros2 run mysimrobot text_command_node.py
```

LLM cevabi ne olursa olsun ROS tarafina sadece su alanlar tasinir:

```json
{
  "action": "go_to_object",
  "object": "cube",
  "color": "blue",
  "target_id": "blue_cube"
}
```

Desteklenmeyen komut, bilinmeyen hedef veya bozuk LLM cevabi geldiginde
`text_command_node.py` gorevi yayinlamaz. `hybrid` modda LLM calismazsa sistem
mevcut kural tabanli yorumlayici ile devam eder.

## Bilinen Hedefleri Duzenleme

Sabit hedef koordinatlari `config/known_targets.yaml` dosyasinda tutulur.
Yeni hedef eklemek veya hedefin robot tarafindan yaklasilacak noktasini
degistirmek icin bu dosya duzenlenir.

Ornek hedef tanimi:

```yaml
blue_cube:
  label: mavi kup
  object: cube
  color: blue
  object_pose:
    x: -2.5
    y: 3.3
  goal_pose:
    x: -2.5
    y: 2.45
    yaw: 1.5708
```

Alanlar:

- `label`: Loglarda gorunen insan okunur hedef adi
- `object`: Komut parser'indan gelen nesne tipi
- `color`: Komut parser'indan gelen renk
- `object_pose`: Nesnenin simülasyondaki gercek konumu
- `goal_pose`: Robotun gitmesi istenen yaklasma konumu

Dosya degistikten sonra yeniden derle:

```bash
colcon build --packages-select mysimrobot
source install/setup.bash
```

## Renk Algilama MVP'si

`scripts/color_detector_node.py`, robot kamerasindan gelen `/camera/image_raw`
goruntusunu dinler ve kirmizi, mavi, yesil renkli hedefleri basit renk esigi
ile algilar. Ayrica `/camera/depth/image_raw` ve kamera bilgisi varsa hedefin
yaklasik 3B konumunu hesaplar. TF hazirsa bu konumu `map` frame'ine de
donusturur.

`scripts/goal_sender_node.py` bu algilama konusunu dinler ve komut verilen
hedef renginin kamera tarafindan gorulup gorulmedigini raporlar.

Simülasyon calisirken ayri bir terminalde baslat:

```bash
ros2 run mysimrobot color_detector_node.py --ros-args -p use_sim_time:=true
```

Algilama sonuclarini izlemek icin:

```bash
ros2 topic echo /smart_robot/color_detections
```

Komut verilen hedefin kamera tarafindan gorulup gorulmedigini izlemek icin:

```bash
ros2 topic echo /smart_robot/target_observation
```

Ornek cikti:

```json
{
  "image_width": 640,
  "image_height": 480,
  "detections": [
    {
      "color": "blue",
      "label": "mavi hedef",
      "pixel_x": 318.4,
      "pixel_y": 241.2,
      "normalized_x": -0.004,
      "normalized_y": 0.007,
      "area_ratio": 0.018,
      "confidence": 0.6,
      "depth_m": 1.42,
      "camera_point": {
        "frame_id": "camera_link_optical",
        "x": 0.02,
        "y": 0.01,
        "z": 1.42
      },
      "map_point": {
        "frame_id": "map",
        "x": -2.48,
        "y": 3.14,
        "z": 0.36
      }
    }
  ]
}
```

`map_point` alani gorunmuyorsa genelde SLAM/TF henuz hazir degildir veya depth
topic'i gelmiyordur. Kontrol icin:

```bash
ros2 topic list | grep camera
```

Bu adimda algilama navigasyon hattina baglanmistir. Renkli hedef icin guncel
`map_point` varsa `goal_sender_node.py` Nav2 hedefini bu konumdan otomatik
uretir. Hedefin tam ustune gitmemek icin nesneye yaklasik `0.75m` mesafede
duracak bir yaklasma noktasi hesaplanir. `map_point` veya robot TF'i hazir
degilse sistem otomatik olarak `config/known_targets.yaml` koordinatina doner.
Robot algilanan hedefe zaten yeterince yakinsa `kaynak=camera_already_near`
logu basilir ve mevcut konum korunur.
Eger ilk hedef YAML ile baslatilir ve robot hareket ederken kamera gecici
olarak daha iyi bir `map_point` bulursa, `goal_sender_node.py` aktif Nav2
hedefini kamera hedefiyle bir kez gunceller.

Zemindeki renkli rota cizgilerinin hedef sanilmasini azaltmak icin kamera
kaynakli hedeflerde varsayilan filtreler vardir:

- `detected_goal_min_depth`: `0.45m`
- `detected_goal_min_z`: `0.08m`

Kamera kaynakli hedef uretmeyi gecici kapatmak icin:

```bash
ros2 run mysimrobot goal_sender_node.py --ros-args \
  -p use_sim_time:=true \
  -p use_detected_map_goal:=false
```

Bu filtreleri test amacli degistirmek icin:

```bash
ros2 run mysimrobot goal_sender_node.py --ros-args \
  -p use_sim_time:=true \
  -p detected_goal_min_depth:=0.30 \
  -p detected_goal_min_z:=0.05
```

## Calistirma

Projeyi derlemek icin:

```bash
colcon build
source install/setup.bash
```

Her yeni terminalde:

```bash
source install/setup.bash
```

Robotu Gazebo'da baslatmak icin:

```bash
ros2 launch mysimrobot launch_sim.launch.py
```

Bos dunyada baslatmak icin:

```bash
ros2 launch mysimrobot launch_sim.launch.py world:=src/mysimrobot/worlds/empty.world
```

SLAM icin:

```bash
ros2 launch mysimrobot online_async_launch.py use_sim_time:=true
```

Nav2 icin:

```bash
ros2 launch mysimrobot navigation_launch.py use_sim_time:=true
```

RViz icin:

```bash
rviz2
```

Harita kaydetmek icin:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maps
```

## Klasor Yapisi

```text
config/       ROS 2, Nav2, SLAM, RViz ve kontrol ayarlari
description/  Robot URDF/Xacro tanimlari
launch/       Simülasyon, navigasyon ve robot baslatma dosyalari
media/        Demo gorselleri
scripts/      Python ROS 2 node'lari
worlds/       Gazebo dunya dosyalari
```

## Tamamlanan Ilk Adimlar

Bu repoda ilk MVP icin su parcalar hazirlandi:

1. `scripts/text_command_node.py` metin komut alir ve JSON gorev uretir.
2. `scripts/goal_sender_node.py` JSON gorevi Nav2 hedefine cevirir.
3. A1/A2/A3 yukleri kirmizi, mavi ve yesil hedefler olarak renklendirildi.
4. Hedef koordinatlari `config/known_targets.yaml` dosyasina tasindi.
5. `dur` komutu aktif Nav2 hedefini iptal edecek sekilde eklendi.
6. Kamera goruntusunden kirmizi, mavi ve yesil renk algilayan node eklendi.
7. `goal_sender_node.py` komut verilen hedef rengini kamera algilamasiyla
   eslestirir ve `/smart_robot/target_observation` yayinlar.
8. Renk algilama node'u depth ve TF varsa `camera_point` ve `map_point`
   hesaplar.
9. `goal_sender_node.py`, `map_point` hazirsa Nav2 hedefini kamera verisinden
   uretir; degilse YAML hedefine geri duser.
10. Hedef YAML ile baslasa bile hareket sirasinda kamera hedefi gorurse aktif
    Nav2 hedefi kamera `map_point` konumuyla bir kez guncellenir.
11. Komut yorumlama mantigi `scripts/command_interpreter.py` dosyasina ayrildi.
12. Komut yorumlayici `rule`, `hybrid` ve `llm` modlarini destekleyecek sekilde
    hazirlandi.
13. LLM/API ayarlari icin `.env` okuma ve `.env.example` sablonu eklendi.
14. `mavi kupun yanina git`, `mavi olan nesneye yaklaş`, `robotu durdur` gibi
    komutlar ayni JSON gorev formatina cevrilir.
15. Yeni node'lar `ros2 run mysimrobot ...` ile calisacak sekilde kuruluma eklendi.

## Sonraki Teknik Adimlar

Bundan sonraki isler:

1. Kamera hedefi hareket sirasinda surekli iyilesirse kontrollu coklu yeniden
   planlama stratejisi ekle.
2. Secilen LLM servisiyle gercek komut testleri yap ve prompt/validasyon
   davranisini iyilestir.
3. Renk tabanli algilamanin yerine veya yanina nesne sinifi algilayan model
   ekle.
4. Dil modeli entegrasyonunda ayni JSON gorev formatini koru.
5. Sesli komut katmanini metin komut arayuzune bagla.
