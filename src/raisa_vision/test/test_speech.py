from raisa_vision.speech_node import (
    DEFAULT_GREETING_WAV,
    DEFAULT_PASSING_WAV,
    PlaybackGate,
    resolve_clip,
)


def test_resolve_clip_keywords() -> None:
    g1 = resolve_clip('Halo, ada yang bisa dibantu?')
    assert g1 is not None and g1.kind == 'greeting' and g1.path == DEFAULT_GREETING_WAV

    g2 = resolve_clip('greeting')
    assert g2 is not None and g2.kind == 'greeting'

    p1 = resolve_clip('Permisi, saya mau lewat.')
    assert p1 is not None and p1.kind == 'passing' and p1.path == DEFAULT_PASSING_WAV

    p2 = resolve_clip('passing')
    assert p2 is not None and p2.kind == 'passing'

    assert resolve_clip('teks acak tidak dikenal') is None
    assert resolve_clip('') is None


def test_playback_gate_mutex_and_cooldown() -> None:
    gate = PlaybackGate(cooldown_s=5.0)
    assert gate.try_acquire('greeting', now=10.0)
    # Blocked while another clip is playing (even different kind).
    assert not gate.try_acquire('passing', now=10.5)
    gate.release()

    # Same kind blocked during cooldown, different kind allowed.
    assert not gate.try_acquire('greeting', now=12.0)
    assert gate.try_acquire('passing', now=12.0)
    gate.release()

    # Same kind allowed again after cooldown expires.
    assert gate.try_acquire('greeting', now=15.1)
    gate.release()


if __name__ == '__main__':
    test_resolve_clip_keywords()
    test_playback_gate_mutex_and_cooldown()
    print('test_speech OK')
