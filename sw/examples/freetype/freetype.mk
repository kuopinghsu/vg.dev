# FreeType for the example: found by pkg-config, or given, for example
#   make freetype FT_CFLAGS=-I/opt/freetype/include/freetype2 FT_LIBS=/opt/freetype/lib/libfreetype.a FONT=my.ttf
FT_CFLAGS ?= $(shell pkg-config --cflags freetype2 2>/dev/null)
FT_LIBS   ?= $(shell pkg-config --libs freetype2 2>/dev/null)
FONT      ?= $(firstword $(wildcard /System/Library/Fonts/Supplemental/Arial.ttf \
                 /usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf \
                 /usr/share/fonts/truetype/dejavu/DejaVuSans.ttf /usr/share/fonts/dejavu-sans-fonts/DejaVuSans.ttf))
FT_CHECK   = @[ -n "$(FT_LIBS)" ] || { echo "FreeType not found: install it (macOS: brew install freetype, Debian: libfreetype-dev) or set FT_CFLAGS and FT_LIBS"; exit 2; }; \
	     [ -f "$(FONT)" ] || { echo "no font file: set FONT=file.ttf"; exit 2; }
