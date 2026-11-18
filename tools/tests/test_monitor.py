import pytest

pytest.importorskip("tkinter")
pytest.importorskip("serial")
pytest.importorskip("matplotlib")

from monitor import parse_status  # noqa: E402


def test_parse_status_reads_state_and_profile():
    linha = "# estado=PREHEAT perfil=LTLT BT=46.25 SP=0.00 pot=0.0% fan=0.0% falha=NONE pronto=0"
    assert parse_status(linha) == ("PREHEAT", "LTLT")
    assert parse_status("D,1000,IDLE,28.25") is None
    assert parse_status("# perfil desconhecido: XYZ (use HTST, MTMT ou LTLT)") is None
