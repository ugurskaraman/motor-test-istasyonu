#!/bin/bash
#==============================================================================
# test.sh - LED testi: programı MPLAB X simülatöründe (mdb) çalıştırıp kırmızı
#           LED'in (RD3) ve kalp atışı LED'inin (RD2) birlikte yanıp
#           söndüğünü ve aralığın 500 ms olduğunu (1 Hz) doğrular.
# Kullanım : ./test.sh            (önce build.sh ile derler)
#            TOGGLES=6 ./test.sh  (kontrol edilecek toggle sayısı)
#
# Adım 6'dan itibaren kırmızı LED bir durum göstergesidir. Simülatörde PC
# yok: 1 s boyunca geçerli paket gelmediği için bağlantı "koptu" sayılır ve
# LED yavaş yanıp söner (500 ms yanık / 500 ms sönük). Bu test o yanıp
# sönmenin aralığını ölçer. Sensör de yok: sarı LED RD4 sürekli yanık. RD2
# kalp atışı aynı 500 ms fazından sürüldüğü için kırmızıyla aynı anda
# değişir; PORTD değerleri 0x1C / 0x10. LED önceliklerinin tamamı ve kalp
# atışının her durumda (acil stop dahil) sürmesi test_safety.sh'de.
#
# Yöntem:
#   1) PORTD'ye ilk yazmada (başlangıç, LED'ler 0) durulur.
#   2) Sonra değer koşullu veri kesme noktalarıyla sırayla PORTD = 0x1C
#      (kırmızı yandı) ve 0x10 (söndü) yazmalarında durulur; her durmada PORTD ve
#      stopwatch (iki durma arası süre) okunur.
#   Zamanlama artık Timer1 kesmesine bağlı olduğu için aralık 500 ms'den en
#   fazla birkaç komut çevrimi sapabilir; sınır ±0,5 ms.
#==============================================================================
source "$(dirname "$0")/test_lib.sh" test_led

TOGGLES=${TOGGLES:-4}
echo "LED testi: simülasyon çalışıyor ($TOGGLES toggle)..."
check_led "$TOGGLES" 499.5 500.5
finish "LED TESTİ"
