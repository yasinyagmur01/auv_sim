# Tasarım kararları

SIM_SPEC Bölüm 0.7 gereği: belgede açık bırakılan her tasarım kararı burada
tek satırla kayıt altına alınır. En yeni kayıt en altta.

## M0 — iskelet ve parametre sistemi

1. **Karışık birimli vektörler** (`added_mass_diag`, `damping.linear_diag`,
   `damping.quadratic.roll_pitch_yaw`): `unit: dimensionless` verildiğinde
   değerler **SI kabul edilir** ve boyut doğrulaması yapılmaz; `source`
   alanında bileşen birimleri yazılır. Alternatif olarak `unit` bir **birim
   listesi** olabilir (ör. `unit: [cm, m]`), o zaman her bileşen ayrı çevrilir.
   (SIM_SPEC 7.4 notu.)
2. **Boyut doğrulaması `expected=None` ile atlanabilir**; bu yalnızca karışık
   birimli vektörler ve saf sayı tabloları (PWM değerleri) içindir.
3. **`inertia` alanı varsayılan olarak referans noktasına göredir**
   (`inertia_about: origin`). `inertia_about: cog` verilirse paralel eksen
   teoremiyle `I_o = I_g − m·S(r_g)·S(r_g)` uygulanır.
4. **Kuadratik sönümde eksen düzeyindeki belirsizlik alana taşınır.**
   `d_quad = ½·ρ·Cd·A` alanda lineer olduğu için `sigma_pct` alana da d_quad'a
   da aynı yüzdeyi verir. Belirsizlik hem eksen hem alan düzeyinde tanımlıysa
   hata fırlatılır.
5. **İtici konum/yön vektörleri çıplak liste olarak yazılabilir**
   (SIM_SPEC 7.4'teki örnek böyledir); bu durumda birim SI (konum m, yön
   boyutsuz) ve kaynak araç dosyasının kendisi kabul edilir. Belirsizlik
   tanımlamak isteyen tam parametre bloğu kullanabilir.
6. **Yön vektörleri daima normalize edilir.** Norm 1'den %1'den fazla
   saparsa uyarı loglanır; sıfır vektör hatadır. (Örnek dosyadaki 0.707
   değerleri %0.015 sapar, sessizce normalize edilir.)
7. **Kuadratik sönüm su yoğunluğuna bağlı olduğundan araç ortamla birlikte
   kurulur**: `build_vehicle(spec, env)`. `VehicleParams.rho_ref`, d_quad'ın
   hangi ρ ile hesaplandığını kayıt altına alır.
8. **Atalet tensörü elemanları pozitif kırpmaya tabi değildir** (köşegen dışı
   sıfırlar bozulurdu). Bunun yerine `M = M_RB + M_A` kurulurken simetri ve
   pozitif tanımlılık doğrulanır; sağlanmazsa hata fırlatılır.
9. **Pozitif kırpma tabanı** nominalin `1e-6` katıdır (`sampling.POSITIVE_FLOOR_FRAC`);
   nominali sıfır olan bileşenin tabanı da sıfırdır. Her kırpma WARNING olarak
   loglanır.
10. **Örnekleme sırası alfabetiktir.** YAML'daki anahtar sırası değişse de aynı
    seed aynı örneği verir. Belirsizliği olmayan parametre hiç rastgelelik
    tüketmez, böylece yeni bir belirsizlik eklemek kendinden önceki çekimleri
    bozmaz.
11. **Vektör/matris parametrelerde bileşenler bağımsız çekilir**; korelasyon
    modellenmez. `sigma_pct`, bileşen başına `|nominal|·pct/100` std demektir,
    bu yüzden nominali sıfır olan bileşen sıfır kalır.
12. **`range` yalnızca `[alt, üst]` biçiminde ve bütün bileşenlere ortaktır.**
13. **Ofsetli birimler (degC, degF) desteklenmez**; bütün birimler çarpımsal
    kabul edilir.
14. **Konfigürasyon hash'i** ham YAML sözlüğünün sıralı JSON serileştirmesinin
    sha256'sıdır; yorum satırları ve biçimlendirme hash'i etkilemez.
15. **Zemin düzdür.** Şartname Madde 4.2.1 zeminin eğimli/engebeli olabileceğini
    söyler; yükseklik haritası sonraki aşamaya bırakıldı. `EnvParams.altitude(z)`
    irtifayı `flat_depth − z` olarak verir (Şartname Madde 7.2.2, Oto İrtifa).

## M1 — 1-DOF dikey model

16. **Kilitli serbestlikler kısıt olarak çözülür.** `dof_mask` verildiğinde
    `ν̇_serbest = (M[serbest, serbest])⁻¹ · τ_serbest` hesaplanır. Bu, kilitli
    eksenlerdeki kısıt kuvvetlerinin tam karşılığıdır; M⁻¹'i alıp sonucu
    maskelemek gibi bir yaklaşım yapılmaz.
17. **Coriolis terimleri M1'de yoktur ve bu bir yaklaşım değildir.** Heave
    kipinde ν = [0,0,w,0,0,0] için C(M,ν)·ν'nin öteleme bloğu −S(a)·ν₂ = 0
    olur (ν₂ = 0). Dönme bloğundaki katkı ise kilitli serbestliklere düşer.
18. **Sönümün argümanı bağıl hız ν_r'dir** (`ν − [R(q)ᵀv_c_n; 0]`), çünkü
    sürükleme fiziksel olarak suya göre hıza bağlıdır. Akıntının kalan
    terimleri (M_A·a_c, C_A) M3'te eklenecek; ω = 0 iken ikisi de birebir
    sıfırdır, bu yüzden M1/M2'de eksiklik doğurmaz.
19. **Çıktı dosyaları duvar saati zamanı içermez.** Determinizm (SIM_SPEC 2.3,
    T12) köken kaydının önüne alındı: aynı konfigürasyon + seed iki koşuda bit
    bit aynı dosyaları verir. Koşunun ne zaman yapıldığı dosya mtime'ından
    okunur; meta verideki `run_id` ise deterministik bir özettir.
20. **CSV biçimi:** ilk satır `# source: sim`, satır sonu daima `\n`, sayılar
    `%.17g` (birebir gidiş-dönüş ve platformdan bağımsız metin).
21. **Parquet yazımı eklenmedi;** yalnızca CSV. pandas/pyarrow bağımlılığı
    çekirdek pakete girmesin diye ertelendi (SIM_SPEC 6 "CSV/Parquet" diyor,
    biri yeterli).
22. **Zaman ızgarası `t0 + k·dt` olarak yeniden hesaplanır,** adım adım
    biriktirilmez; böylece kayan nokta birikimi koşudan koşuya fark yaratmaz.
23. **`log_interval` kayıt sıklığını ayırır.** İntegrasyon daima `dt` ile
    yapılır; kayıt varsayılan olarak CLI'da 0.02 s'dir (60 s'lik koşuda
    60k yerine 3k satır). İlk ve son adım daima kaydedilir.

## M2 — tam 6-DOF

24. **Hızlı yollar matris yollarıyla birebir aynıdır.** `coriolis_force` ve
    `damping_force`, 6×6 matris kurmadan doğrudan C·ν ve D·ν hesaplar;
    `np.cross` yerine `cross3` kullanılır (3-vektörde ~10 kat hızlı). Üçü de
    matris/NumPy karşılıklarıyla rastgele durumlarda birebir eşitlik testine
    bağlıdır -- hız için doğruluk feda edilmez.
25. **M simetrisi adım döngüsünde değil, `Simulator` kurulurken doğrulanır.**
    Simetri kontrolü göreli ölçeğe duyarlıdır (`atol·max|M|`).
26. **Atalet tensörü yüklemede fiziksel geçerlilik kontrolünden geçer:**
    simetrik, pozitif tanımlı ve asal momentler üçgen eşitsizliğini
    (I₁ + I₂ ≥ I₃) sağlamalı.
27. **Araç hangi ortamla kurulduysa o ortamda koşulur.** d_quad ½·ρ·Cd·A ile
    türetildiyse `VehicleParams.d_quad_needs_rho` True olur ve `Simulator`
    farklı ρ'lu bir ortamda açıkça hata verir.
28. **T4 yalnızca enerjiye bakmaz.** Yanlış bir C matrisi de enerjiyi
    koruyabileceği için açısal momentumun NED'de korunumu ikinci, bağımsız
    invaryant olarak ayrıca test edilir.
29. **T12 belirsizlik taşıyan konfigürasyonla koşar.** Test şablonundaki araçta
    hiç sigma yoktur; T12 onunla koşsaydı örnekleme yolunu hiç sınamadan
    geçerdi. Bunu bir koruma testi sabitler.

## M3 — Akıntı ve yüzey

30. **Akıntı yalnızca sönüm argümanı değil, dört ayrı terime girer.**
    `ν_r = ν − [v_c_b; 0]` sönüm ve C_A'da kullanılır; C_RB mutlak hız ν ile
    hesaplanır (rijit gövde ivmesi yere göredir); buna ek olarak
    `−M_A·a_c` terimi vardır; `a_c = [S(ω_b)·v_c_b; 0]`, çünkü NED'de sabit
    akıntının gövde çerçevesindeki türevi `d/dt(Rᵀ·v_c_n) = −S(ω_b)·v_c_b`'dir.
    Bu terim yalnızca araç dönerken sıfırdan farklıdır ve ayrı bir kuvvet
    kaynağı (`current_accel`) olarak loglanır.
31. **Akıntı üniform ve zamanla sabittir.** Derinliğe göre profil, dalga
    kaynaklı yörüngesel hız ve türbülans yoktur. Şartname deniz ortamında
    koşulduğu için bu, bilinen ve belgelenen en büyük basitleştirmedir;
    kablo (τ_ext) ile birlikte en olası hata kaynağıdır.
32. **Batmış hacim tablosu φ = θ = 0'da üretilir.** `V_sub(h)` ve `r_b(h)`
    yalnızca derinliğin fonksiyonudur. Sonucu: **model su hattı alanından
    doğan doğrultma momentini (metasantrik etki) vermez.** Yüzen bir cisim
    modelde ancak r_b − r_g mesafesinden kararlı olur. Bu eksiklik
    `test_table_does_not_provide_waterplane_restoring` ile kayıt altındadır;
    tam batmış koşullarda (yarışma görevinin tamamı) etkisi yoktur.
33. **Tabloda ekstrapolasyon yapılmaz, uç değere kırpılır.** Tablonun
    altında hacim 0, üstünde `v_total` kabul edilir.
34. **`relative_velocity` akıntı sıfırken ν'nin kendisini döner (kopya değil).**
    Bilinçli bir hız kararı; hiçbir kuvvet kaynağı diziyi yerinde
    değiştirmediği için güvenlidir ve bu koşul
    `test_force_sources_do_not_mutate_the_state` ile sabitlenmiştir.
35. **Hareket denklemi ikinci, bağımsız bir uygulamayla çapraz denetlenir.**
    `tests/test_m2m3_crosscheck.py` SIM_SPEC 4.2'yi yalnızca açık matris
    çarpımlarıyla yeniden yazar ve simülatörün toplam kuvvetiyle rastgele
    300 durumda 1e-12 bağıl toleransta karşılaştırır. Her hız optimizasyonu
    ve her yeniden yapılandırma bu denetimden geçmek zorundadır.

## M4 — İticiler

36. **İtici itkisi durumun parçasıdır.** Birinci derece gecikme
    (`ḟ = (f_cmd − f)/T`) nedeniyle `f`, durum vektörüne eklenir:
    `x = [p_n, q, ν, f_thr]`, uzunluk `13 + n_itici`. Böylece gecikme de
    RK4 ile tutarlı integre edilir; ayrı bir Euler adımı yoktur. İtici
    yoksa vektör 13 elemanlı kalır (geriye dönük uyumlu).
37. **İtki eğrisi tablo dışında ekstrapolasyon yapmaz.** PWM ve gerilimde
    iki boyutlu lineer interpolasyon; tablo sınırlarında kırpma. Ölçülmemiş
    bölgede uydurma itki üretmemek için bilinçli seçim. Ölü bant tablonun
    içinde kodlanır (ölü bant aralığında sıfır itki).
38. **İtki yalnızca PWM ve gerilime bağlıdır.** İlerleme hızının etkisi
    (advance ratio / J), pervane girdabı, itici-itici ve itici-gövde
    etkileşimi, pervane tork reaksiyonu modellenmez. Gerçek araçta ileri
    hızda itki düşer; bu, ileri seyir hızının **iyimser** tahmin edilmesi
    anlamına gelir.
39. **Varsayılan batarya gerilimi eğrideki en yüksek değerdir** (dolu
    batarya). Gerilim düşüşü senaryoya `voltage=` ile verilmelidir;
    çağrılabilir de olabilir (`voltage(t)`).
40. **Komut PWM ya da doğrudan newton olabilir.** `ThrusterBank.curve is None`
    ise komutlar newton kabul edilir; geometriyi eğriden bağımsız sınamak
    ve ters dağıtım çıktısını doğrudan uygulamak için.
41. **Ters dağıtım (kontrolcü) kapsam dışıdır.** Yalnızca `pseudo_inverse` ve
    `achievable_wrench` yardımcıları sağlanır. `pseudo_inverse` itici
    doymasını ve ölü bandı dikkate almaz, bu yüzden ürettiği `f` fiziksel
    olarak ulaşılamaz olabilir. `achievable_wrench`, istenen τ'nun gerçekten
    üretilebilen bileşenini (`B·B⁺·τ`) verir.
42. **Örnek araç ileri seyirde pitch'te kararsızdır ve bu düzeltilmemiştir.**
    C_A'dan çıkan Munk momenti `M = (A_w − A_u)·u·w` pitch'i artırır; örnek
    dosyadaki dönme sönümü (`roll_pitch_yaw: [0.5, 0.6, 0.6]`, "örnek"
    değerler) bunu bastırmaya yetmez ve araç ±80°'ye salınır. Momentin
    kapalı formla uyuştuğu `test_munk_moment_matches_closed_form` ile
    doğrulanmıştır: **fizik doğru, parametreler yetersiz.** Örnek senaryo
    (`examples/example_scenario.py`) bu hâli ve dönme sönümü artırılmış
    kararlı hâli yan yana koşar. Simülasyonun varlık nedeni tam olarak bu
    tür bir bulgunun havuza girmeden önce görülmesidir; örnek değerleri
    "düzeltmek" bulguyu gizlemek olurdu.

## M5 — Doğrulama altyapısı (çift doğrulama)

43. **Doğrulama katmanı simülatörün dışında durur.** `uwsim/verify/` hiçbir
    şeyi simülatöre eklemez; onu kara kutu gibi kullanır. Böylece bir
    doğrulama hatası fiziği kirletmez ve tersi.
44. **"Çift doğrulama" üç ayrı anlamda uygulanır, çünkü her biri farklı bir
    hata sınıfını yakalar:**
    * **İkinci uygulama** (`tests/test_m2m3_crosscheck.py`): SIM_SPEC 4.2
      yalnızca açık matris çarpımlarıyla yeniden yazılır. Hızlı yollardaki
      (`cross3`, `coriolis_force`, `damping_force`) ve yeniden
      yapılandırmalardaki hataları yakalar. Fiziği belgeye karşı denetler.
    * **İkinci integratör** (`verify/reference.py`): aynı türev
      `scipy.integrate.solve_ivp` DOP853'e verilir. Zaman integrasyonunu
      ve adım boyu seçimini denetler. **Türev fonksiyonunu denetlemez** --
      iki yol da onu çağırır; bu sınır modülün başında yazılıdır.
    * **Kapalı form** (`verify/benchmarks.py`): yedi problem elle
      türetilmiş analitik çözüme karşı ölçülür. Türev fonksiyonunun
      kendisini denetleyen tek yol budur.
45. **Kıyasların en değerlisi momentsiz presesyondur.** Eksenel simetrik bir
    cisimde `Ω = ω₃·(J₁ − J₃)/J₁` yalnızca Coriolis-merkezkaç teriminden
    doğar. Yanlış bir C matrisi enerjiyi de, açısal momentumu da koruyabilir
    ama presesyon hızını tutturamaz. Kıyasın boş olmadığı, Coriolis
    kapatılınca presesyonun hiç olmamasıyla ayrıca gösterilir.
46. **Güç dengesi iki ayrı artıkla ölçülür.** `νᵀMν̇ − νᵀτ` (loglanan
    ivmeden, **tam**) makine sıfırı olmalı ve `M·ν̇ = τ` çözümünü denetler.
    `d(KE)/dt|sayısal − νᵀτ` ise merkezi farkın kesme hatasını taşır ve
    `log_interval²` ile küçülür; ikisi karıştırılırsa sağlıklı bir koşu
    hatalı görünür (ilk ölçümde göreli artık 2e-2 çıkmıştı, tam artık
    5.7e-15'ti).
47. **Hidrostatik potansiyel dönüşü de içerir:**
    `U = (B − W)·z − W·(R·r_g)_z + B·(R·r_b)_z`. Doğrultma momentinin
    enerjisi buradan gelir, dolayısıyla `KE + U` korunumu moment
    kollarını da denetler -- yalnızca kuvvetleri değil. Batmış hacim
    tablosu varken bu kapalı form geçersizdir ve fonksiyon hata verir.
48. **Gözlenen yakınsama mertebesi ardışık tahminlerin ortancasıdır.** En
    büyük adımda yüksek mertebeli terimler hâlâ etkili (ölçülen ≈3.2), en
    küçük adımda hata referansın gürültü tabanına yaklaşıyor (ölçülen ≈5.9);
    ortanca ikisine de dayanıklıdır. Ölçülen ortanca **4.0 civarı**, yani
    RK4 beklendiği gibi davranıyor.
49. **Yakınsama çalışmasında adım boyu süreyi tam bölmek zorundadır.**
    Bölmezse koşu `round(duration/dt)` adımda biter, son an `duration`dan
    farklı olur ve iki ayrı ana ait durumlar karşılaştırılır; mertebe
    sessizce ~2 çıkar ve hata 1e5 kat büyük görünür. Artık açıkça
    reddedilir. `Simulator.run` de bu durumda uyarır (sonucu yine doğru
    etiketler).
50. **Açı farkı `2·arccos(|a·b|)` ile ölçülmez.** a ≈ b iken arccos'un
    türevi sonsuza gittiği için açı ~2e-8'in altında ölçülemez, sonra
    birden tam sıfıra düşer; bu, 4. mertebe yakınsamanın 2'ye düşmüş gibi
    görünmesine yol açar. Bağıl kuaterniyon üzerinden
    `2·atan2(‖vec‖, |w|)` kullanılır ve 1e-12 radyana kadar doğrudur.
51. **Duyarlılık analizi parametrelerin kendi belirsizlikleriyle yapılır.**
    8.3'ün sorusu "hangi parametre fizikte en etkili" değil, **"hangisinin
    belirsizliği sonucu en çok bozar"**dır; o yüzden perturbasyonlar
    YAML'daki `sigma`/`sigma_pct`/`range` değerlerinden gelir, keyfi bir
    ±%10'dan değil.
52. **SIM_SPEC 8.3'ün sırası kısmen doğrulanır ve bu böyle raporlanır.**
    Ağırlık/kaldırma, **derinlik sapmasında** ezici biçimde birinci
    (σ/nominal ≈ %99): net kaldırma kuvveti iki büyük sayının küçük farkı
    olduğu için (W ≈ 225.6 N, B ≈ 227.6 N) hacimdeki %3 belirsizlik net
    kuvvetin **işaretini** bile belirsiz kılar. Ama **yatay yolda** sıra
    tersine döner; orada ileri hızı belirleyen kuadratik sönümdür. Yani
    8.3 evrensel bir sıralama değil, metriğe bağlı bir sıralamadır. Sonuç
    değiştirilmek yerine olduğu gibi `docs/VALIDATION.md`'ye yazılır.
53. **"Sıralama zaman ufkuna bağlı" diye kaydedilen bulgu yanlıştı ve
    geri alındı.** 3-4 örnekle koşulduğunda kısa ufukta (6 s) derinlik
    sıralaması tersine dönüyor gibi görünmüştü. 8 örnekle tekrar
    edildiğinde her iki ufukta da ağırlık/kaldırma birinci çıktı: gözlenen
    fark örnekleme gürültüsüydü. σ tahmininin kendi göreli hatası 3
    örnekte %50'dir ve bu payla sıra okunamaz -- yani 62'de yazılan uyarıya
    bu analizin kendisi takılmıştır. Geçerli olan tek bağımlılık **metrik
    bağımlılığıdır** (52). Düzeltme
    `test_weight_buoyancy_dominates_depth_at_both_horizons` ile
    sabitlenmiştir.
54. **Duyarlılık senaryosu dönme sönümü artırılmış araçla koşar.** Örnek
    aracın pitch kararsızlığı (karar 42) metrikleri kaotik yapar ve
    duyarlılık sinyalini boğar. Kararsızlığı göstermek örnek senaryonun
    işi; duyarlılık analizinin işi parametre etkisini ölçmek.
55. **`docs/VALIDATION.md` üretilir, elle yazılmaz.** İçindeki her sayı o
    koşuda gerçekten ölçülmüştür; `python -m uwsim.verify.report` ile
    yeniden üretilir. Rapor baştan neyi garanti **etmediğini** de söyler:
    parametrelerin gerçek araca uygunluğu ancak havuz/deniz ölçümüyle
    doğrulanır ve bu donanım gerektirir.
56. **Kuvvet kaynağı adları tekil olmak zorundadır.** Döküm ada göre
    anahtarlanır; iki kaynak aynı adı taşısa toplam kuvvet yine doğru
    olurdu ama döküm birini yutar ve hata ayıklamanın birincil aracı
    sessizce yanıltıcı hâle gelirdi. `Simulator` bunu kurulurken engeller.
57. **`command`/`voltage` verilip `thrusters` unutulursa hata verilir.**
    Eskiden komut sessizce yok sayılırdı; bu, fark edilmesi en zor hata
    türüdür (koşu çalışır, sonuç yanlıştır).
58. **SIM_SPEC 11'in tasarım şartı iddia edilmez, kanıtlanır.**
    `tests/test_extensibility.py` `uwsim` içinde hiçbir satır
    değiştirmeden yeni bir kuvvet kaynağı (`τ_ext` yerine basit bir kablo
    kuvveti) tanımlar ve onun kuvvet dökümünde, CSV'de, meta veride ve
    güç denetiminde doğru göründüğünü gösterir. Aynı dosya, kapsam dışı
    bırakılan gerçek kablo modeli için şablondur.
59. **Donanım gerektiren işler açıkça sınır olarak bırakılmıştır.**
    SIM_SPEC 11'in sensör katmanı (IMU/basınç/GPS gürültü modelleri
    datasheet gerektirir), kablo modeli (gerçek kablo özellikleri) ve
    havuz/deniz doğrulaması bu kapsamın dışındadır. Yapılabilen her şey
    yapılmıştır; yapılamayanın nedeni `docs/VALIDATION.md` Bölüm 0'da
    yazılıdır.
60. **Değişmezlik testleri referanssız bir dördüncü doğrulama yoludur.**
    `tests/test_invariance.py` fiziğin yapısal özelliklerini sınar: aynı
    problemi NED z ekseni etrafında döndürmek yörüngeyi aynı miktarda
    döndürmeli ve **gövde hızlarını hiç değiştirmemeli** (sapma
    kovaryansı); x, y ötelemek hiçbir şeyi değiştirmemeli; sönüm
    kapatıldığında hareket zamanda tersinir olmalı. Hiçbiri referans
    çözüme ya da kapalı forma ihtiyaç duymaz, bu yüzden bağımsızdır.
61. **Akıntıda zaman tersinirliği akıntının da ters çevrilmesini gerektirir.**
    `ν_r = ν − [v_c_b; 0]` olduğundan yalnızca `ν → −ν` yapmak
    `ν_r' = −ν − [v_c_b; 0]` verir, oysa tersinirlik `−ν_r` ister; ikisi
    ancak `v_c = 0` ise eşittir. Akıntı da ters çevrilince eşitlik sağlanır
    ve `a_c' = [S(−ω)·(−v_c_b); 0] = a_c` olur (değişmemesi gerekir, çünkü
    `M_A·a_c` terimi ν̇ ile birlikte işaret değiştirmez). Bu bir kusur değil,
    akıntının tercihli bir yön tanımlamasının sonucudur; test akıntının
    denklemlere tam olarak bir akış yönü gibi girdiğini doğrular.
62. **Sıralama iddiaları yeterli örnekle sınanır.** σ tahmininin kendi
    göreli hatası `1/√(2(n−1))`'dir: 4 örnekte %58, 12 örnekte %21. İlk
    denemede 4 örnekle koşulan sıralama testi kararsızdı (3 örnekte geçip
    4 örnekte geçmiyordu). Çözüm: `run_sensitivity`'ye grup filtresi
    eklenerek maliyet düşürüldü ve örnek sayısı iddiayı taşıyacak düzeye
    çıkarıldı. Bir testin rastgele geçmesi geçmemesinden kötüdür.
63. **Serbestlik maskesi varken güç dengesi artığı sıfır değildir ve bu
    doğrudur.** Kilitli serbestlikte ν̇ sıfırlanır ama ν sıfır olmayabilir;
    farkı kapatan kısıt kuvveti iş yapar, dolayısıyla `νᵀMν̇ − νᵀτ` artığı
    o serbestlikteki **kısıt gücüne** eşittir. Ölçülen: tam 6-DOF'ta
    1.5e-16, heave kilitliyken ≈1 W. Enerji denetimi tam 6-DOF koşularla
    yapılır; bu ayrım hem `uwsim/verify/energy.py` başında hem bir testte
    kayıtlıdır, ki ileride maskeli bir koşuda yüksek artık görüp birisi
    simülatörü bozuk sanmasın.
64. **CI isteğe bağlı bağımlılıkları da kurar.** `.[dev]` ile kurulduğunda
    `trimesh` bulunmadığı için T7b'nin mesh testleri `importorskip` ile
    sessizce atlanıyordu, yani **M3'ün kabul kriteri CI'da hiç
    sınanmıyordu.** Artık `.[dev,mesh,plot]` kurulur, ayrı bir adım
    bağımlılıkların gerçekten içeride olduğunu doğrular ve `pytest -rs`
    atlanan testleri raporlar. Atlanan bir kabul testi geçen bir teste
    benzer; en sinsi hata türü budur.
65. **Raporun sonuç düzyazısı da veriden türetilir, elle yazılmaz.**
    İlk sürümde sonuç bölümü 6 örneklik bir koşuya bakılarak elle
    yazılmıştı; örnek sayısı 24'e çıkarılınca ölçülen birinci sıra
    değişti ve rapor **kendi tablosuyla çelişen** bir cümle taşır hâle
    geldi. Artık grup adları, sıralar ve yüzdeler `SensitivityStudy`den
    okunur; 8.3'ten sapan gruba verilen açıklama da gruba özeldir
    (`_DEVIATION_NOTES`), genel bir cümle her gruba yapıştırılmaz ve
    bilinmeyen grup için hiçbir mekanizma uydurulmaz. Karar 54'ün
    ("her sayı ölçülmüştür") düzyazıya da uygulanmış hâlidir.
66. **Pozitif büyüklükler için normal dağılım yanlış seçimdir; biliniyor,
    henüz düzeltilmedi.** `sigma_pct: 50` taşıyan sönüm parametrelerinde
    normalden çekilen örneklerin ~%2.3'ü negatife düşüyor ve pozitiflik
    tabanına kırpılıyor (koşu günlüğünde görünür, karar 11). Kırpma
    sonucu az miktarda yanlı yapar. Doğrusu lognormal dağılımdır;
    `uwsim/params/sampling.py`'de parametre başına dağılım seçimi
    (`distribution: normal | lognormal | uniform`) eklenmeli. Rapor bu
    sınırı kendi sonuç bölümünde açıkça yazar.

## M6a — ayrık zaman omurgası

67. **Komut hesabı türev fonksiyonundan çıkarıldı.** M4'te komut kancası
    `derivative()` içinden çağrılıyordu; RK4 türevi adım başına **dört kez**,
    ara zamanlarda ve ara durumlarla değerlendirir. Saf bir zaman
    fonksiyonu için bu zararsızdı, ama durum taşıyan bir kontrolcü ara
    adımlarda dört kez ilerletilince `dt`'ye bağımlı davranır. Artık komut
    dış döngüde, kontrol periyodu başına **tam bir kez** hesaplanır ve
    `ZeroOrderHold` periyot boyunca tutar. T13 bunu sayarak kanıtlar
    (sayaç periyot sayısına eşit, `4 × adım sayısı` değil).
68. **`derivative()` saf kalır: RNG yok, yan etki yok, ayrık ilerletme yok.**
    Gürültü türev içinde çekilse RK4'ün dört değerlendirmesi dört farklı
    gürültü görürdü; türev artık `dt`'den bağımsız bir fonksiyon olmaz,
    determinizm `dt`'ye bağlanır ve `verify/reference.py`'nin DOP853 çapraz
    doğrulaması anlamsızlaşır (değişken adımlı integratör farklı sayıda
    değerlendirme yapar). Bu kural, M5'in bütün doğrulama altyapısının
    M6 sonrası da geçerli kalmasının tek sebebidir.
69. **Otonomi yığını gerçek durumu göremez; yapısal olarak.**
    `autonomy.step(t, bus)` imzasında `State` yoktur, veri yolu salt
    okunurdur ve her `Measurement.value` **kopyadır** (görünüm olsa `.base`
    üzerinden bütün durum vektörüne ulaşılabilirdi). T16 bunu dört bağımsız
    yolla sınar. Mükemmel durum geri beslemesiyle test edilen bir kontrolcü
    geçer ama sahada batar.
70. **Sensör RNG akışı ada göre türetilir, liste sırasına göre değil**
    (`SeedSequence([seed, sha256(ad)])`). Sıraya bağlı olsaydı listeye bir
    sensör eklemek var olanların gürültüsünü kaydırır ve bütün eski koşular
    yeniden üretilemez hâle gelirdi. T14 bunu açıkça sınar.
71. **Koşu başında her sensör sıfırlanır** (`reset()`). Sensörler bias ve
    fix durumu taşır; aynı nesne iki koşuda kullanılırsa ikinci koşu
    birincinin bias'ıyla başlar ve determinizm (SIM_SPEC 2.3) **sessizce**
    kırılır.
72. **Kontrol periyodu `dt`'nin tam katı olmak zorunda.** Değilse hata.
    M5'te `duration/dt` tam sayı olmadığında yakınsama mertebesinin
    sessizce 2 çıktığı tuzağın (karar 7) aynısıdır: tam kat olmazsa kontrol
    anları ızgaraya düşmez ve zamanlama kayar.
73. **Kanal başına ayrı zaman dizisi; ileri-doldurma yapılmaz.** Ayrık
    katmanlar farklı oranlarda örneklenir ve tek bir geniş tabloya
    sığmazlar. 1 Hz'lik bir GPS ölçümünü 50 Hz'e doldurmak, grafikte 50 kat
    daha fazla bilgi varmış gibi gösterir ve RMSE hesabını sessizce bozar.
    Çıktı uzun (long) biçimli ayrı bir CSV'dir (`*.channels.csv`).
74. **Kanal kaydı `t_sample` taşır, teslim anını değil.** Gecikme
    `t − t_sample` farkından okunur. Kayıt teslim anını taşısa kestirim
    metrikleri (RMSE) yanlış hizalanırdı. T18 ikisini ayrı ayrı sınar.
75. **Koşu sonundaki kayıt anında teslim yapılmaz.** O anda otonomi
    koşmaz, yani teslim edilecek ölçümün tüketicisi yoktur; kuyrukta kalan
    ölçümler kaybolur. Bu doğrudur, çünkü gerçekten hiç varmamışlardır.
    Teslim edilen ölçüm sayısı `floor((T − dt − τ_lat)·r) + 1`'dir ve bu
    testte kapalı formla yazılıdır (ilk yazımda test varsayımı yanlıştı,
    kod haklıydı -- HANDOVER §8'deki dördüncü tuzağın tekrarı).
76. **Sınır ve sağlık denetimi koşuyu durdurabilir.** Zemin teması, yüzey
    ihlali, `‖ν‖` sınırı, NaN/Inf ve kuaterniyon normu denetlenir. Sessizce
    devam etmek, zeminin içinden geçen "başarılı" görev koşuları üretirdi.
    Iraksama **hata fırlatır** (`DivergenceError`), olaylar kayda geçer.
77. **PWM aralık dışı komut sessizce kırpılmaz, hata verir.** Kırpma,
    dağıtım katmanının sınırları gözetmediğini gizler; M4'teki "komut
    sessizce yok sayılıyordu" kusurunun (karar kaydı 9) aynı sınıfı.
    Reddedilen komut tutulan değeri de değiştirmez.
78. **Komutun birimi itki eğrisinin varlığına bağlıdır.** Eğri varsa komut
    PWM ve sınırlar `[1100, 1900]`; eğri yoksa komut doğrudan newton ve
    sınır ayrıdır. Tek bir sınır kümesi kullanılsa newton cinsinden bir
    komut PWM sınırına çarpardı.
79. **İvmeölçer için `TruthView.nu_dot` tembel hesaplanır.** İvmeölçer
    özgül kuvvet ölçer ve bu `ν̇`yi gerektirir; `ν̇` bütün kuvvet modelinin
    çözülmesi demektir. Her adımda çözmek yerine yalnızca ivmeölçer
    örneklediğinde çözülür. Sayısal türev **alınmaz**: gürültüyü yükseltir
    ve modelin kendi bilgisini çöpe atar.

## M6b — sensör katmanı

80. **Beyan edilen `sigma` ile gerçek gürültü ayrı tutulur.**
    `Measurement.sigma` sensörün **beyan ettiği** belirsizliktir; kestirimci
    onu kullanır. İkisini bilinçli olarak ayırmak, beyan yanlışken filtre
    tutarlılığının bozulduğunu gösteren T29'u mümkün kılar. Gerçek hayatta
    en sık yapılan hata budur.
81. **Datasheet dönüşümü tek bir yerde.** Datasheet'ler gürültüyü spektral
    yoğunluk verir (`°/√h`, `m/s/√h`); örnek başına sapma `σ_c/√Δt`'dir ve
    yalnızca `white_sigma` içinde hesaplanır. Yanlış yapılırsa gürültü
    örnekleme oranıyla sessizce ölçeklenir. T15 doğru değişmezi sınar:
    sabit süreli pencerenin **ortalamasının** sapması orandan bağımsızdır.
82. **Gürültü yoğunlukları `dimensionless` + `source`.** `rad/s/√Hz` pint
    ile ifade edilemez. SIM_SPEC 7.4'ün `added_mass_diag` için verdiği
    kararın (karar 1) aynısı. Boyutu ifade edilebilen alanlar (`latency`,
    `position`, `min_range`, ...) ise boyut denetiminden geçer: `latency`
    yerine `kg` yazılırsa yükleme çöker (T8 disiplini).
83. **Araç yazılımının varsaydığı ρ, ortamın gerçek ρ'sundan ayrı bir
    parametredir** (`DepthSensor.rho_assumed`). Tatlı su varsayımıyla
    denize girmek 10 m'de **25 cm** sistematik derinlik hatası demektir;
    ortalaması alınarak yok edilemez ve kare içinde yüzeye çıkma puanını
    etkileyecek büyüklüktedir. Ayrı parametre olmasa bu hata simüle
    **edilemezdi**.
84. **Altimetre dikey mesafe değil eğik mesafe ölçer.** Huzme konisi
    içindeki en yakın dönüş alınır: düz zeminde `h/cos(max(tilt − α, 0))`.
    Koni dikeyi içeriyorsa (küçük eğim) okuma tam dikey mesafedir, yani
    geniş huzme küçük eğimleri **gizler**. Zemin geometrisi
    `uwsim/environment/seabed.py`'de ayrı bir arayüzdür, böylece M12'de
    eğimli zemin eklenince sensör kodu değişmez.
85. **Menzil dışı ölçüm `valid=False` döner; sıfır ya da son değer
    döndürülmez.** Kontrolcü son değeri gerçek bir ölçüm sanar ve bu en
    sinsi hata kaynağıdır. Aynı sebeple `MeasurementBus.value()` varsayılan
    değerin **açıkça** verilmesini zorunlu kılar.
86. **DVL'in yer ve su referansları ayrı kanallarda yayınlanır**
    (`dvl.ground`, `dvl.water`), biri geçerliyken diğeri açıkça geçersiz.
    Tek bir "hız" kanalı yayınlamak, kestirimcinin bu ayrımı görmesini
    imkânsız kılardı: 0.3 m/s akıntıda iki referans 10 dakikada **180 m**
    farkeder.
87. **DVL gürültüsü huzme bazında üretilir, sonra geometriden geri
    çözülür.** Böylece anizotropi kendiliğinden doğar ve beyan edilen σ da
    ondan türetilir: Janus 30°'de `(DᵀD)⁻¹ = diag(2, 2, 1/3)`, yani yatay
    belirsizlik dikeyin **2.45 katı**. Köşegen tek bir σ ile taklit etmek
    bu yapıyı yok eder ve kestirimciyi yatayda iyimser yapar.
88. **GNSS hatası beyaz değil, Gauss-Markov + beyazdır.** Gerçek GNSS
    hatası dakikalar mertebesinde ilintilidir (iyonosfer, çoklu yol).
    Beyaz varsayımı filtreyi iyimser yapar: ardışık ölçümleri bağımsız
    sanıp kovaryansını fazla düşürür. T29'un aradığı hata sınıfı tam budur.
89. **GNSS fix kapısı antene bakar, araç referans noktasına değil,**
    ve her yüzeye çıkış TTFF bedelini **yeniden öder**. Araç yatıkken
    gövde üstündeki anten suya girebilir; kapı yönelime bağlıdır. TTFF
    doğrudan puandır: `SP = GP × (kalan/600)`.
90. **GNSS dikey bileşen yayınlamaz.** GNSS'in dikey hatası yatayın 2-3
    katıdır ve araçta zaten basınç sensörü var; dikeyi GNSS'ten almak kötü
    mühendisliktir.
91. **Manyetometre ham alan vektörü yayınlar, kerteriz hesaplamaz.** Eğim
    telafisi yönelim bilgisi gerektirir ve yönelim kestirimcinin işidir.
    Sensörün kendi çıktısını yorumlaması, kestirimcinin hatasını sensöre
    taşırdı. İtici akımının alan bozulması modellenir
    (`current_coupling`): kerterizi **komutla ilintili** hâle getiren,
    pratikte en can sıkıcı gerçek hata.
