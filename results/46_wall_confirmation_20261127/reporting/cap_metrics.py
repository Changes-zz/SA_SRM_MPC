"""Actual recovery including a second reduction during the response window."""
def recovery(limits, stamp, base=.4, response_window=1.):
    before=[x for x in limits if x['ros']<=stamp]
    initially_restricted=bool(before and before[-1]['target_limit']<base-1e-9)
    drops=[x['ros'] for x in limits if stamp<=x['ros']<=stamp+response_window+1e-9 and x['target_limit']<base-1e-9]
    anchor=max(drops) if drops else stamp if initially_restricted else None
    restored=stamp if anchor is None else next((x['ros'] for x in limits if x['ros']>=anchor and x['target_limit']>=base-1e-9),None)
    return {'latency_s':None if restored is None else restored-stamp,'redropped':bool(drops),'already_base':not initially_restricted}
