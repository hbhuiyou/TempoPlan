"""Combine independent task evaluation with explicit visual grasp evidence."""


def verify_grasp(result, state):
    result=dict(result)
    attempts=state.get('attempts',[])
    verdict=attempts[-1].get('verdict','missing') if attempts else 'missing'
    result['visual_grasp_verdict']=verdict
    if verdict!='held':
        result.update(success=False,reason='visual_grasp_not_verified')
    return result
