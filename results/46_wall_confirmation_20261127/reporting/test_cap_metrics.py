import pytest
from cap_metrics import recovery


def events(*pairs):
    return [{'ros':t,'target_limit':v} for t,v in pairs]


def test_a_base_cap_before_reveal_does_not_hide_a_later_reduction():
    result=recovery(events((9.,.4),(10.6,.25),(11.25,.4)),10.)
    assert result['already_base'] and result['redropped']
    assert result['latency_s']==pytest.approx(1.25)


def test_multiple_reductions_require_the_last_response_to_recover():
    result=recovery(events((9.,.4),(10.1,.25),(10.4,.4),(10.8,.25),(11.4,.4)),10.)
    assert result['latency_s']==pytest.approx(1.4)


def test_a_preexisting_restriction_is_measured_from_reveal():
    result=recovery(events((9.5,.25),(10.7,.4)),10.)
    assert not result['already_base'] and result['latency_s']==pytest.approx(.7)


def test_recovery_without_a_subsequent_base_event_is_missing():
    assert recovery(events((9.,.4),(10.5,.25)),10.)['latency_s'] is None


def test_a_later_separate_occlusion_is_outside_the_response_window():
    result=recovery(events((9.,.4),(11.2,.25),(11.8,.4)),10.)
    assert result['latency_s']==0. and not result['redropped']


def test_the_deadline_itself_is_included_in_the_recovery_audit():
    assert recovery(events((9.,.4),(11.,.25),(11.6,.4)),10.)['latency_s']==pytest.approx(1.6)
