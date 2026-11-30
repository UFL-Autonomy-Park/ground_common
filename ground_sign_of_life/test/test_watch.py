# SPDX-License-Identifier: MPL-2.0
import pytest

from ground_sign_of_life import SIGN_OF_LIFE_RATE_HZ, SIGN_OF_LIFE_TIMEOUT_S
from ground_sign_of_life.watch import SignOfLifeWatch


def test_dead_until_the_first_sign_of_life():
    watch = SignOfLifeWatch(0.6)
    assert not watch.alive(100.0)
    assert watch.age_s(100.0) is None


def test_alive_within_the_timeout_dead_after():
    watch = SignOfLifeWatch(0.6)
    watch.arrived(10.0)
    assert watch.alive(10.0)
    assert watch.alive(10.6)
    assert not watch.alive(10.61)
    assert watch.age_s(10.5) == pytest.approx(0.5)


def test_comes_back_alive():
    watch = SignOfLifeWatch(0.6)
    watch.arrived(10.0)
    assert not watch.alive(20.0)
    watch.arrived(20.0)
    assert watch.alive(20.1)


def test_timeout_tolerates_two_missed_messages():
    period_s = 1.0 / SIGN_OF_LIFE_RATE_HZ
    assert 2.5 * period_s < SIGN_OF_LIFE_TIMEOUT_S < 3.5 * period_s


@pytest.mark.parametrize('timeout_s', [0.0, -1.0, float('nan'), float('inf')])
def test_bad_timeout_refused(timeout_s):
    with pytest.raises(ValueError):
        SignOfLifeWatch(timeout_s)
