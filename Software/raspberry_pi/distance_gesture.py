"""Classify a single MediaPipe hand for lamp control."""
import math


def distance_gesture(landmarks, categories=(), *, brightness=False):
    commands = ('Open_Palm', 'Closed_Fist') if brightness else ('Thumb_Up', 'Thumb_Down')
    for category in categories:
        threshold = .70 if brightness and category.category_name == 'Open_Palm' else .85
        if category.score >= threshold and category.category_name in commands:
            return category.category_name.lower()
    if len(landmarks) != 21:
        return None
    points = [(p.x, p.y, p.z) for p in landmarks]
    if not all(math.isfinite(v) for p in points for v in p):
        return None
    wrist = points[0]
    palm_width = math.dist(points[5], points[17])
    if palm_width < 1e-6:
        return None
    straight, curled = [], []
    for base in (5, 9, 13, 17):
        mcp, pip, tip = points[base], points[base+1], points[base+3]
        proximal = [b-a for a, b in zip(mcp, pip)]
        distal = [b-a for a, b in zip(pip, tip)]
        scale = math.hypot(*proximal)*math.hypot(*distal)
        if scale < 1e-10:
            return None
        cosine = sum(a*b for a, b in zip(proximal, distal))/scale
        pip_radius = math.dist(pip, wrist)
        tip_radius = math.dist(tip, wrist)
        straight.append(cosine >= .8 and tip_radius >= 1.12*pip_radius)
        curled.append(cosine <= .45 and tip_radius <= 1.15*pip_radius)
    if all(straight[:2]) and all(curled[2:]) and math.dist(points[8], points[12]) >= .55*palm_width:
        return 'victory'
    if brightness:
        if sum(straight) >= 3 and not any(curled):
            return 'open_palm'
        if all(curled) and not any(category.score >= .85 and category.category_name in ('Thumb_Up', 'Thumb_Down')
                                   for category in categories):
            return 'closed_fist'
    return None
