package simulator

import "math"

// Simulated request/reply on the existing relative navigation channel.
// The timeout is a simulation parameter, not a published Starbase value.
const towerReplyLifetime = 0.25

type towerReply struct {
	at, armAcross, baseAcross float64
	ready                     bool
}

func (b *Booster) requestsCatch() bool {
	return b.returnChecked && b.plan.Decision == landingCommitted && b.towerLink && b.landingPoweredPhase() && b.abortReason == landingAbortNone &&
		!b.captureRecovery && b.propulsion.RunningEngines() >= b.terminalLandingEngineCount()
}

func (b *Booster) exchangeTowerStatus() {
	if !b.requestsCatch() {
		b.towerReply = towerReply{}
		return
	}
	if !b.towerObsFresh {
		return
	}
	t := b.tower
	b.towerReply = towerReply{
		at: b.elapsed, armAcross: b.towerArmAcross, baseAcross: b.towerBaseArmAcross,
		ready: t.ArmCloseSpeed > 0 && t.ArmTrackAccel > 0 && t.ArmTrackSpeed > 0 &&
			math.Abs(b.towerArmAcross) <= t.ArmTrackRange &&
			b.towerArmGap >= t.ArmGap && b.towerArmGap <= t.ArmOpenGap,
	}
}

func (b *Booster) towerGo() bool {
	age := b.elapsed - b.towerReply.at
	return b.towerReply.ready && age >= 0 && age <= towerReplyLifetime && b.requestsCatch()
}
