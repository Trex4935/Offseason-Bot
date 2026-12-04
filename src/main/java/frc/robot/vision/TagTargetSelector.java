package frc.robot.vision;

import java.util.Collection;

/**
 * Picks which tag a command should follow, and stops it from flickering between tags.
 *
 * <ul>
 *   <li>Specific ID requested: follow only that tag; anything else counts as "no target".
 *   <li>Any tag ({@code id <= 0}): latch onto the most centered tag and keep it while it stays
 *       visible, even if another tag becomes more centered. Only switch once it is lost.
 * </ul>
 */
public final class TagTargetSelector {
  private final int requestedId;
  private int lockedId = -1;

  /** @param requestedId tag ID to follow, or 0 / negative for "any tag" */
  public TagTargetSelector(int requestedId) {
    this.requestedId = requestedId;
  }

  /** Forget the latched tag. Call from a command's initialize(). */
  public void reset() {
    lockedId = -1;
  }

  /**
   * @param freshObservations sightings already filtered for freshness
   * @return the tag to follow, or {@code null} if there is none
   */
  public TagObservation select(Collection<TagObservation> freshObservations) {
    int wanted = requestedId > 0 ? requestedId : lockedId;
    if (wanted > 0) {
      TagObservation match = findMostCentered(freshObservations, wanted);
      if (match != null || requestedId > 0) return match;
    }
    // "Any tag" mode and the latched tag is gone: pick a new one.
    TagObservation best = findMostCentered(freshObservations, -1);
    lockedId = best == null ? -1 : best.id();
    return best;
  }

  /** Most centered sighting of {@code id} (or of any tag if id <= 0). Two cameras may see one tag. */
  private static TagObservation findMostCentered(Collection<TagObservation> obs, int id) {
    TagObservation best = null;
    for (TagObservation o : obs) {
      if (id > 0 && o.id() != id) continue;
      if (best == null || Math.abs(o.txDegrees()) < Math.abs(best.txDegrees())) best = o;
    }
    return best;
  }
}
