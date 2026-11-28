# Vendored fonts (redistributable)

| File | Family / weight | Source | License |
|------|-----------------|--------|---------|
| Inter-Bold.otf, Inter-ExtraBold.otf, Inter-Black.otf | Inter (static OTF) | https://github.com/rsms/inter (Debian `fonts-inter`) | SIL OFL 1.1 - `LICENSE-Inter-OFL-1.1.txt` |
| DejaVuSans-Bold.ttf | DejaVu Sans Bold | https://dejavu-fonts.github.io (Debian `fonts-dejavu-core`) | Bitstream Vera / DejaVu license - `LICENSE-DejaVu.txt` |
| LiberationSans-Bold.ttf | Liberation Sans Bold | https://github.com/liberationfonts (Debian `fonts-liberation`) | SIL OFL 1.1 - `LICENSE-Liberation-OFL.txt` |

The production targets use **Inter ExtraBold** (see `configs/default.yaml`);
the other files are kept for the font comparison in
`docs/feasibility_report.md`.  Glyph outlines are read with fontTools and
flattened to polylines; the fonts are not modified.
