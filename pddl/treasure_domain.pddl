; Experimental Robotics Laboratory - Assignment 2: planned treasure hunt
; Reference domain for PlanSys2 (POPF). Locations: start, a, b, c, d.
;
; One change from the reference domain: search_marker does not require (target ?l).
; No action adds (target ?l) (the read_clue executor does), so for POPF it is a static
; fact and (marker_in_view ?r ?l) can never become true in start or in a location that
; is not a target yet. POPF (ros-humble-popf 1.0.1) crashes with a segmentation fault
; when an action deletes such a fact, and move_to deletes (marker_in_view ?r ?from).
; Without the condition the plans do not change: a marker is still searched only where
; read_clue, pick_key or claim_treasure need it, and those require a target, key_at or
; treasure_at location.

(define (domain treasure_hunt)
  (:requirements :strips :typing :durative-actions)

  (:types
    robot
    location
  )

  (:predicates
    (robot_at ?r - robot ?l - location)
    (robot_free ?r - robot)                  ; one action at a time
    (target ?l - location)                   ; a marker is expected in ?l
    (marker_in_view ?r - robot ?l - location) ; the marker in ?l is in the camera view
    (clue_read ?l - location)
    (key_at ?l - location)
    (treasure_at ?l - location)
    (has_key ?r - robot)
    (treasure_found)
  )

  ; navigation towards a location (Nav2 or a go-to-point controller)
  (:durative-action move_to
    :parameters (?r - robot ?from ?to - location)
    :duration (= ?duration 10)
    :condition (and
      (at start (robot_free ?r))
      (at start (robot_at ?r ?from)))
    :effect (and
      (at start (not (robot_free ?r)))
      (at start (not (robot_at ?r ?from)))
      (at start (not (marker_in_view ?r ?from)))
      (at end (robot_at ?r ?to))
      (at end (robot_free ?r)))
  )

  ; rotate in place until the expected marker is detected
  (:durative-action search_marker
    :parameters (?r - robot ?l - location)
    :duration (= ?duration 5)
    :condition (and
      (at start (robot_free ?r))
      (over all (robot_at ?r ?l)))
    :effect (and
      (at start (not (robot_free ?r)))
      (at end (marker_in_view ?r ?l))
      (at end (robot_free ?r)))
  )

  ; call the oracle with the detected marker ID and update the knowledge base
  (:durative-action read_clue
    :parameters (?r - robot ?l - location)
    :duration (= ?duration 1)
    :condition (and
      (at start (robot_free ?r))
      (over all (robot_at ?r ?l))
      (over all (marker_in_view ?r ?l)))
    :effect (and
      (at start (not (robot_free ?r)))
      (at end (clue_read ?l))
      (at end (robot_free ?r)))
  )

  (:durative-action pick_key
    :parameters (?r - robot ?l - location)
    :duration (= ?duration 1)
    :condition (and
      (at start (robot_free ?r))
      (at start (key_at ?l))
      (over all (robot_at ?r ?l))
      (over all (marker_in_view ?r ?l)))
    :effect (and
      (at start (not (robot_free ?r)))
      (at end (not (key_at ?l)))
      (at end (has_key ?r))
      (at end (robot_free ?r)))
  )

  (:durative-action claim_treasure
    :parameters (?r - robot ?l - location)
    :duration (= ?duration 1)
    :condition (and
      (at start (robot_free ?r))
      (at start (treasure_at ?l))
      (at start (has_key ?r))
      (over all (robot_at ?r ?l))
      (over all (marker_in_view ?r ?l)))
    :effect (and
      (at start (not (robot_free ?r)))
      (at end (treasure_found))
      (at end (robot_free ?r)))
  )
)