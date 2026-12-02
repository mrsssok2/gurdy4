"""One shared movement lexicon (flag brain_movement_lexicon, INC-2026-12-02-32 / -33 / -36 / -38 / -39) and the general
takeoff-and-go / no-dropped-words / question / negation rules (flags brain_takeoff_go_wide, brain_no_dropped_words,
brain_questions_general, brain_negation_general). Regexes only: the router and the agent both read them."""
import re

DESCEND_RE = re.compile(
    r"\b(?:land|landing|touch(?:ed|es)? down|set (?:yourself |us )?down|settle (?:down|on the floor)|put yourself down|"
    r"come down|get down|go down|bring yourself down|lower yourself|drop down|descend|sink down|ease down|"
    r"once you(?:'re| are) down)\b", re.I)
CLIMB_RE = re.compile(r"\b(?:go up|fly up|climb|rise|ascend|go higher|all the way up|up to the (?:ceiling|top)|as high as|"
                      r"lift up|float up)\b", re.I)
TOP_RE = re.compile(r"\b(?:all the way up|to the (?:very )?top|up to the ceiling)\b", re.I)
FLIGHT_EXTRA_RE = re.compile(r"\b(?:airlift(?:ing)?|by air|airborne|aloft)\b", re.I)
TAKEOFF_ANY = (r"(?:take ?off|lift ?off|hop (?:up|into the air)|jump into the air|get airborne|go airborne|launch|pop up|"
               r"fly up|rise up|go up into the air)")
TAKEOFF_ANY_RE = re.compile(rf"\b{TAKEOFF_ANY}\b", re.I)
GO_TO_RE = re.compile(rf"\b{TAKEOFF_ANY}\b\s*(?:,\s*)?(?:(?:and|then|now)\s+)*(?:(?:go|head|fly|move|travel|come|get|zip)\s+)?"
                      r"(?:(?:over|straight|right)\s+)?(?:to|toward|towards|into)\b"
                      r"(?=\s+(?:the|my|that|this|room|our|your)\b)", re.I)          # a place / object, never a height
BY_AIR_GO_RE = re.compile(r"\b(?:head|go|move|travel|get|come)\s+(?:over\s+)?(?:to|toward|towards|into)\b(?=[^.?!]*\bby air\b)",
                          re.I)
GO_VERB_RE = re.compile(r"\b(?:go|head|fly|zip|pop)\s+(?:and\s+)?(?:look|see|check|visit|inspect|find|explore|watch|"
                        r"\w+)\b(?:\s+(?:at|on|over|around))?\s+(?:the|that|this|my|a)\s+\w+", re.I)
Q_GENERAL_RE = re.compile(r"^\s*(?:are you (?:allowed|able|permitted|supposed)|is it (?:ok|okay|safe|allowed|possible|legal)|"
                          r"do you|does it|am i allowed|may you|would it be (?:ok|okay|safe|allowed)|can you|could you|"
                          r"will you ever|have you ever)\b", re.I)
POLITE_REQUEST_RE = re.compile(r"^\s*(?:can|could|will|would) you\b.*\b(?:to|into|toward|towards)\s+(?:the|room|my|a)\b", re.I)
POLITE_ACTION_RE = re.compile(r"^\s*(?:can|could|will|would) you\s+(?:please\s+)?(?:take ?off|lift ?off|hover|fly|hop|pop|"
                              r"get|grab|fetch|bring|land|go|come|carry|pick|climb|rise|move|walk|head|set|touch)\b", re.I)
RULE_TOPIC_RE = re.compile(r"\b(?:allowed|permitted|ever|safe|legal(?:ly)?|limit|people|person|kids?|children|crowd|over "
                           r"(?:people|someone|anyone|humans)|near (?:people|someone|anyone|kids|children))\b", re.I)
NEG_GENERAL_RE = re.compile(
    r"\b(?:don'?t|do not|didn'?t|did not|doesn'?t|not|no|never|without|stop)\b(?:\s+(?!fly\b|flying\b|flight\b|take\b|"
    r"taking\b)[\w']+){0,4}?\s+(?:fly(?:ing)?|flight|take ?off|taking off|go airborne|by air|in the air)\b", re.I)


def is_question(text: str) -> bool:
    """A yes / no question about the rules or abilities, not a command; 'can you go to the X?' stays a request."""
    t = text.strip()
    if not (t.endswith("?") and Q_GENERAL_RE.search(t)) or POLITE_REQUEST_RE.search(t):
        return False
    if POLITE_ACTION_RE.search(t) and not RULE_TOPIC_RE.search(t):
        return False                                      # "could you get me the box?": a polite request
    return True
