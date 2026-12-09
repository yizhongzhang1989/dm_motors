"""Verify pre-GO measurement provenance without imposing document creation order."""
import math


def require_predeclared(documents, admission, started):
    """documents contains (immutable reference, decoded document) pairs.

    Callers must also verify current bytes against each immutable reference.
    Both documents must precede the admission that pins them, and actual GO.
    Their order relative to each other has no measurement meaning.
    """
    admitted = admission['at']
    if not all(math.isfinite(t) for t in (admitted, started)):
        raise ValueError('Nonfinite admission/GO time')
    if not 0 <= admitted < started:
        raise ValueError('Admission must precede actual GO')
    if not documents:
        raise ValueError('No prospective documents')
    for reference, document in documents:
        when = document['at']
        if not math.isfinite(when) or not 0 <= when < admitted:
            raise ValueError('Document must precede admission')
        if reference not in admission['ingress_files']:
            raise ValueError('Document bytes not pinned by admission')
    return True
