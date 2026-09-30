# Unknowns

1. Does the retail PC bundle header/entry layout match `formats/bundlev2.md`? (Entry bytes +0x08..0x10 unexplained; platform ids for retail PC.)
2. Debug-data block (resource names) format and the "has string table" flag bit.
3. Exact compression scheme per block for PC (zlib assumed).
4. Executable SHA-256 of the supported release(s).
5. Which bundle(s) contain Paradise City sections, and how sections/streaming cells are organised.
6. Type-id table for retail resources (textures, meshes, materials, collision, vehicles...).
7. Original simulation rate (must be measured, not guessed).
8. Texture format/swizzle/mip layout on PC; vertex layouts; material/render-state encoding.
9. Whether the target install is Ultimate Box (this project) vs Remastered (rejected by the scanner).
