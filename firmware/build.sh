#!/bin/bash
#==============================================================================
# build.sh - src/main.asm dosyasını pic-as ile derleyip build/ altına HEX üretir
#            (yollar firmware/ klasörüne göre: firmware/build/main.hex).
# Kullanım : firmware/build.sh   (herhangi bir klasörden çağrılabilir)
# Ortam değişkenleriyle araç yolları değiştirilebilir (ör. XC8 3.10 kullananlar):
#   PICAS=/Applications/microchip/xc8/v3.10/pic-as/bin/pic-as ./build.sh
#   DFP=/Applications/microchip/mplabx/vX.YY/packs/Microchip/PIC16Fxxx_DFP/<sürüm>/xc8 ./build.sh
# Derleme anı seçenekleri ve ayrı çıktı klasörü (ör. ters yönlü NTC denemesi):
#   OUT_DIR=build/ntc1 EXTRA_ASFLAGS="-DTEMP_RISES_WITH_ADC=1" ./build.sh
# Derleme, MPLAB X projesi ve PIC'e yükleme: README.md bölüm 5 ve 6.
#==============================================================================
set -euo pipefail

# Betiğin bulunduğu klasöre geç (nereden çağrılırsa çağrılsın çalışsın)
cd "$(dirname "$0")"

# --- Araç yolları ------------------------------------------------------------
# pic-as: varsayılan XC8 v4.00, yoksa kurulu en yeni XC8 sürümü
if [[ -z "${PICAS:-}" ]]; then
    PICAS=$(ls -d /Applications/microchip/xc8/v*/pic-as/bin/pic-as 2>/dev/null | sort -V | tail -1)
fi
# Cihaz destek paketi (DFP): XC8 içinde 16F877A tanımları yok, MPLAB X paketinden alınır
if [[ -z "${DFP:-}" ]]; then
    DFP=$(ls -d /Applications/microchip/mplabx/v*/packs/Microchip/PIC16Fxxx_DFP/*/xc8 2>/dev/null | sort -V | tail -1)
fi
# Araç bulunamazsa denenen yolu ve kurulu sürümleri göster
if [[ ! -x "$PICAS" ]]; then
    echo "HATA: pic-as bulunamadı: ${PICAS:-(otomatik arama sonuç vermedi)}" >&2
    echo "Kurulu XC8 sürümleri:" >&2
    ls -d /Applications/microchip/xc8/v* 2>/dev/null | sed 's/^/  /' >&2 || echo "  (yok)" >&2
    exit 1
fi
if [[ ! -d "$DFP" ]]; then
    echo "HATA: PIC16Fxxx_DFP bulunamadı: ${DFP:-(otomatik arama sonuç vermedi)}" >&2
    echo "Kurulu DFP sürümleri:" >&2
    ls -d /Applications/microchip/mplabx/v*/packs/Microchip/PIC16Fxxx_DFP/* 2>/dev/null | sed 's/^/  /' >&2 || echo "  (yok)" >&2
    exit 1
fi

# --- Derleme -----------------------------------------------------------------
# -mcpu        : hedef işlemci
# -mdfp        : cihaz tanım dosyalarının (xc.inc, config) bulunduğu paket
# -xassembler-with-cpp : #include için C önişlemcisini çalıştır
# -Wl,-presetVec=0h    : resetVec psect'ini 0x0000'a yerleştir
# -Wl,-pintVec=4h      : intVec psect'ini 0x0004'e yerleştir
# -o $OUT/main.hex     : çıktı (yanında .elf, .map, .lst de üretilir)
# EXTRA_ASFLAGS        : ek seçenekler, ör. -DTEMP_RISES_WITH_ADC=1
OUT=${OUT_DIR:-build}
read -r -a EXTRA <<< "${EXTRA_ASFLAGS:-}"
mkdir -p "$OUT"
echo "pic-as: $PICAS"
echo "DFP   : $DFP"
"$PICAS" -mcpu=16F877A \
    -mdfp="$DFP" \
    -xassembler-with-cpp \
    -Wl,-presetVec=0h,-pintVec=4h \
    -Wa,-a -Wl,-Map="$OUT/main.map" \
    ${EXTRA[@]+"${EXTRA[@]}"} \
    -o "$OUT/main.hex" \
    src/main.asm

echo "Derleme başarılı -> $OUT/main.hex"
