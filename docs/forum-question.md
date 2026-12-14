# Draft question for the QNX Global Hackathon Devpost forum

Do not post without the team lead's approval. Related existing thread: "Can hackathon entries publish latency measurements made on QNX 8.0?".

**Title:** Follow-up: publishing counts from our own software (feature ON vs OFF) on the same QNX target?

Hello organisers,

Thank you for the answer in the thread "Can hackathon entries publish latency measurements made on QNX 8.0?". As we understood it, performance or functional evaluations and comparisons of QNX-provided software must not be published, while measurements of the entrant's own software are fine. We would like to check two concrete cases so that our submission stays on the right side of that line.

Our project (ReflexGuard) is a safety monitor running on QNX 8.0 (Quick Start Target Image in QEMU). We would like to publish:

**(a) Counts from our own software with our own feature switched ON vs OFF, on the same QNX target.** Example: in our warehouse robot simulation, "collisions with the simulated person: guard OFF = N, guard ON = 0". Both runs use the same QNX image; the only difference is whether our own safety monitor is enabled. No QNX component is being evaluated or compared.

**(b) Deadline-hit counts of our own threads.** Example: "our monitor thread met its 500 us decision deadline in N of N decisions", and "our CPU-time budget timer fired K times". These describe our own code's behaviour, not a QNX service's performance, and we would not state them as properties of QNX.

We would **not** publish any comparison between QNX and another OS, nor benchmarks of QNX services (scheduler latency, IPC latency, timers, etc.) as such.

Could you please confirm whether (a) and (b) are acceptable in the Devpost description, the README and the demo video? If a particular wording is preferred (for example, avoiding the word "latency" for our own thread's numbers), we are happy to follow it.

Thank you very much for your time.

Best regards,
The ReflexGuard team
