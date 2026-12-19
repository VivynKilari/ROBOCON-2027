# Documents

The official PDFs are not stored in this public repository. Download them from
<http://www.aburobocon2027.id> and put them in this folder; git ignores PDFs.

| Document | Version used |
|---|---|
| ABU Robocon 2027 Rulebook | V1.1 (October 2026) |
| ABU Robocon 2027 Appendix (field drawings) | V1.1 (October 2026) |

If a newer version is published, check the arena dimensions against it. They are
listed in [symbiote_gazebo](../src/symbiote_gazebo/README.md).

## Pictures and videos

`media/` holds what the main README shows: GIFs for the page, and the same scenes as MP4 in
higher quality. `tools/make_media.py` films them in the simulator. After a change to the
robot or arena, build and source the workspace and run:

```bash
python3 docs/tools/make_media.py          # all scenes, takes a few minutes
python3 docs/tools/make_media.py drive    # only one
```

It needs OpenCV, Pillow and NumPy for Python, the Ubuntu font and a graphics card.
