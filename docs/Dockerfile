# Image that turns the AsciiDoc documents in docs/ into PDF.
#
#   docker build -t vg-docs docs
#   docker run --rm --network none -v "$PWD/docs:/docs" vg-docs datasheet.adoc
#
# "make datasheet" does both.
FROM debian:trixie-slim
RUN apt-get update \
 && apt-get install -y --no-install-recommends ruby-asciidoctor-pdf ruby-rouge \
 && rm -rf /var/lib/apt/lists/*
WORKDIR /docs
ENTRYPOINT ["asciidoctor-pdf", "--failure-level", "WARN", "-a", "pdf-theme=datasheet", "-a", "pdf-themesdir=/docs"]
