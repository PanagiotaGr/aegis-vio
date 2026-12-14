from scripts.supervise_gazebo import MAGIC, finalized_bag


def test_incomplete_mcap_is_rejected(tmp_path):
    record = tmp_path / "test.mcap"
    record.write_bytes(MAGIC+b"unfinished")
    assert not finalized_bag(tmp_path)
    (tmp_path / "metadata.yaml").write_text("metadata")
    assert not finalized_bag(tmp_path)
    record.write_bytes(MAGIC+b"fixture"+MAGIC)
    assert finalized_bag(tmp_path)
