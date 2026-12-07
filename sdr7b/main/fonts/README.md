# Fallback glyphs for the UI fonts

LVGL's built-in Montserrat fonts carry ASCII and the symbol glyphs only. These files add Latin-1 and Latin
Extended-A (Turkish ş ğ İ ı, Western and Central European letters), typographic dashes / quotes / ellipsis and €,
so that track titles from AirPlay / DLNA and saved names show correctly. `ui_theme.c` chains them behind the
built-in fonts (`ui_font_*`).

Generated with [lv_font_conv](https://github.com/lvgl/lv_font_conv) 1.5.3 from Montserrat-Medium.ttf of the LVGL 9.5.0
package (SIL Open Font License 1.1):

```
for s in 14 16 20 48; do
  lv_font_conv --font Montserrat-Medium.ttf -r 0xA0-0x17F -r 0x2013-0x2026 -r 0x20AC --size $s --bpp 4 \
               --format lvgl --lv-include lvgl.h --no-prefilter -o ui_latin_$s.c
done
```
