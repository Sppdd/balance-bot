/* llmload: a real on-board AI workload. An open language model (llama.cpp, the version QNX
 * ports) generates text on every CPU at PRIO_AI_LOAD, so the robot shares its processor with
 * genuine neural-network inference instead of a synthetic busy loop. The plant starts it from
 * the dashboard; it writes its throughput and latest text to AI_STATUS for the dashboard. */
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <sched.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <unistd.h>
#include <sys/syspage.h>
#include "llama.h"
#include "ggml-cpu.h"
extern "C" {
#include "protocol.h"
}


/* Steering: the model turns a typed command into an intent, and this code turns the intent
 * into a position. A small model names a place or a relative move reliably, but gets
 * arithmetic like "half a metre right of 0.5" wrong, so it never does any: a grammar (GBNF)
 * forces its reply into {"place": "<a PLACE or here>", "right": <m>, "forward": <m>, "say": "..."}.
 * The floor is a room with a place in each corner; x is right, y is forward. */
static const struct { const char *name; float x, y; } PLACES[] = {
    { "dock", -1.5f, -1.5f }, { "door", 1.5f, -1.5f }, { "table", -1.5f, 1.5f },
    { "window", 1.5f, 1.5f }, { "centre", 0.0f, 0.0f },
};
static const char *STEER_GRAMMAR =
    "root ::= \"{\\\"place\\\": \\\"\" place \"\\\", \\\"right\\\": \" num \", \\\"forward\\\": \" num "
    "\", \\\"say\\\": \\\"\" text \"\\\"}\"\n"
    "place ::= \"here\" | \"dock\" | \"door\" | \"table\" | \"window\" | \"centre\"\n"
    "num ::= \"-\"? [0-3] \".\" [0-9]\n"
    "text ::= [^\"\\\\\\n]+\n";

static std::string steer_prompt(const char *command) {
    static const char *sys =
        "You steer a ball-balancing robot around a room. Places in the room: the dock (back "
        "left), the door (back right), the table (front left), the window (front right), the "
        "centre. Turn the operator's command into JSON. place is where to go, or \"here\" for a "
        "move from where the robot is. right is metres to move right after that (negative is "
        "left), forward is metres to move forward (negative is back); 0.0 for none. \"a little\" "
        "is 0.3. say is one short sentence for the operator.";
    static const char *shots[][2] = {
        { "go to the window", "{\"place\": \"window\", \"right\": 0.0, \"forward\": 0.0, \"say\": \"Rolling to the window.\"}" },
        { "move half a metre to the left", "{\"place\": \"here\", \"right\": -0.5, \"forward\": 0.0, \"say\": \"Moving half a metre left.\"}" },
        { "come back to the middle", "{\"place\": \"centre\", \"right\": 0.0, \"forward\": 0.0, \"say\": \"Returning to the centre.\"}" },
        { "nudge a little forward", "{\"place\": \"here\", \"right\": 0.0, \"forward\": 0.3, \"say\": \"Nudging forward.\"}" },
        { "park at the dock", "{\"place\": \"dock\", \"right\": 0.0, \"forward\": 0.0, \"say\": \"Parking at the dock.\"}" },
        { "drive two metres right", "{\"place\": \"here\", \"right\": 2.0, \"forward\": 0.0, \"say\": \"Driving two metres right.\"}" },
        { "back up one metre", "{\"place\": \"here\", \"right\": 0.0, \"forward\": -1.0, \"say\": \"Backing up one metre.\"}" },
    };
    std::string p = std::string("<|im_start|>system\n") + sys + "<|im_end|>\n";
    for (auto &s : shots)
        p += std::string("<|im_start|>user\n") + s[0] + "<|im_end|>\n<|im_start|>assistant\n" + s[1] + "<|im_end|>\n";
    return p + "<|im_start|>user\n" + command + "<|im_end|>\n<|im_start|>assistant\n";
}

/* The position an intent means, from where the robot is now. Returns false if it means none. */
static bool steer_target(const std::string &answer, const float at[2], float xy[2]) {
    char place[16];
    float right, forward;
    if (sscanf(answer.c_str(), "{\"place\": \"%15[^\"]\", \"right\": %f, \"forward\": %f",
               place, &right, &forward) != 3) return false;
    xy[0] = at[0];
    xy[1] = at[1];
    for (auto &p : PLACES)
        if (!strcmp(place, p.name)) { xy[0] = p.x; xy[1] = p.y; }
    xy[0] += right;
    xy[1] += forward;
    return true;
}

static const char *nearest_place(float x, float y, float *dist) {
    const char *name = PLACES[0].name;
    *dist = 1e9f;
    for (auto &p : PLACES) {
        float d = hypotf(x - p.x, y - p.y);
        if (d < *dist) { *dist = d; name = p.name; }
    }
    return name;
}

/* The robot's state in words, worked out here: the model only phrases it. */
static std::string status_facts(const ai_status *s) {
    char buf[400];
    if (s->live_fallen) {
        snprintf(buf, sizeof buf, "I have just fallen over and am standing back up. Fallen %u times so far.",
                 s->live_falls);
        return buf;
    }
    float d, dt;
    const char *at = nearest_place(s->live_xy[0], s->live_xy[1], &d);
    const char *to = nearest_place(s->live_target[0], s->live_target[1], &dt);
    float go = hypotf(s->live_target[0] - s->live_xy[0], s->live_target[1] - s->live_xy[1]);
    int n = d < 0.15f ? snprintf(buf, sizeof buf, "At the %s. ", at)
                      : snprintf(buf, sizeof buf, "%.1f m from the %s. ", d, at);
    if (go < 0.2f) n += snprintf(buf + n, sizeof buf - n, "Holding position. ");
    else n += snprintf(buf + n, sizeof buf - n, "Heading for %s%s, %.1f m to go. ",
                       dt < 0.3f ? "the " : "a spot near the ", to, go);
    n += snprintf(buf + n, sizeof buf - n, "Leaning %.1f degrees. Balanced for %.0f s. %u missed deadlines. Fallen %u times.",
                  s->live_lean * 57.2958f, s->live_upright, s->live_missed, s->live_falls);
    if (s->live_safe & SAFE_FLAG_DISABLED)
        snprintf(buf + n, sizeof buf - n, " My safety monitor switched off my neural network; the backup controller balances me.");
    else if (s->live_safe & SAFE_FLAG_ACTIVE)
        snprintf(buf + n, sizeof buf - n, " My safety monitor just took over from my neural network.");
    return buf;
}

/* shortcut: ChatML is Qwen's chat format; another model family needs its own template. */
static std::string narrate_prompt(const std::string &facts) {
    static const char *sys =
        "You are the voice of a ball-balancing robot in a room. Say how you are doing as the "
        "robot, in the first person, in one short sentence of at most 15 words. Use only the "
        "facts given. No lists, no markdown.";
    static const char *shots[][2] = {
        { "At the dock. Holding position. Leaning 0.4 degrees. Balanced for 12 s. 0 missed deadlines. Fallen 0 times.",
          "Parked at the dock, steady and upright." },
        { "0.6 m from the centre. Heading for the window, 1.4 m to go. Leaning 2.1 degrees. Balanced for 40 s. 0 missed deadlines. Fallen 1 times.",
          "Rolling toward the window, 1.4 metres left to go." },
        { "1.2 m from the table. Heading for the door, 2.9 m to go. Leaning 6.3 degrees. Balanced for 75 s. 0 missed deadlines. Fallen 0 times.",
          "Leaning into it on my way to the door." },
        { "0.3 m from the door. Holding position. Leaning 0.9 degrees. Balanced for 8 s. 0 missed deadlines. Fallen 2 times.",
          "Holding still just beside the door." },
        { "I have just fallen over and am standing back up. Fallen 1 times so far.",
          "I fell over, standing back up now." },
    };
    std::string p = std::string("<|im_start|>system\n") + sys + "<|im_end|>\n";
    for (auto &s : shots)
        p += std::string("<|im_start|>user\n") + s[0] + "<|im_end|>\n<|im_start|>assistant\n" + s[1] + "<|im_end|>\n";
    return p + "<|im_start|>user\n" + facts + "<|im_end|>\n<|im_start|>assistant\n";
}

static double now_s() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

static ai_status *status;

/* A seqlock write: odd seq while the fields change, even again when they are consistent. */
static void publish(double tps, unsigned long long total, const char *question,
                    const std::string &answer) {
    if (!status) return;
    __atomic_store_n(&status->seq, status->seq + 1, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    status->tps = (float)tps;
    status->tokens = total;
    snprintf(status->question, sizeof status->question, "%s", question);
    size_t keep = sizeof status->answer - 1;  /* the newest text, if the answer outgrows it */
    const char *a = answer.size() > keep ? answer.c_str() + answer.size() - keep : answer.c_str();
    snprintf(status->answer, sizeof status->answer, "%s", a);
    __atomic_store_n(&status->seq, status->seq + 1, __ATOMIC_RELEASE);
}

int main(int argc, char **argv) {
    const char *model_path = argc > 1 ? argv[1] : AI_MODEL;

    /* Drop to the AI priority first: llama.cpp's worker threads inherit it when they start.
     * Round-robin, not FIFO: the workers busy-wait (below), and under FIFO a spinning worker
     * never yields to a same-priority peer that the robot preempted (measured: 2 tokens/s).
     * Round-robin time slices hand the CPU back (183 tokens/s). */
    struct sched_param param = {};
    param.sched_priority = PRIO_AI_LOAD;
    if (SchedSet(0, 0, SCHED_RR, &param) == -1) perror("llmload: SchedSet");

    int fd = shm_open(AI_SHM, O_RDWR | O_CREAT, 0644);
    if (fd == -1 || ftruncate(fd, sizeof(ai_status)) == -1) perror("llmload: shm_open");
    else status = (ai_status *)mmap(nullptr, sizeof(ai_status), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (status == MAP_FAILED) status = nullptr;

    llama_log_set([](ggml_log_level, const char *, void *) {}, nullptr);
    llama_backend_init();
    llama_model *model = llama_model_load_from_file(model_path, llama_model_default_params());
    if (!model) { fprintf(stderr, "llmload: cannot load %s\n", model_path); return 1; }
    const llama_vocab *vocab = llama_model_get_vocab(model);

    int ncpu = _syspage_ptr->num_cpu;
    llama_context_params cp = llama_context_default_params();
    cp.n_ctx = 1024;
    cp.n_batch = 512;
    cp.n_threads = cp.n_threads_batch = ncpu;
    llama_context *ctx = llama_init_from_model(model, cp);
    if (!ctx) { fprintf(stderr, "llmload: cannot create a context\n"); return 1; }
    /* Workers busy-wait for work instead of sleeping (llama.cpp's --poll 100), as a
     * latency-tuned inference server does: every CPU stays busy at priority 9. */
    ggml_threadpool_params tpp = ggml_threadpool_params_default(ncpu);
    tpp.poll = 100;
    ggml_threadpool *tp = ggml_threadpool_new(&tpp);
    if (!tp) { fprintf(stderr, "llmload: cannot create the thread pool\n"); return 1; }
    llama_attach_threadpool(ctx, tp, tp);

    llama_sampler *chat = llama_sampler_chain_init(llama_sampler_chain_default_params());
    llama_sampler_chain_add(chat, llama_sampler_init_top_k(40));
    llama_sampler_chain_add(chat, llama_sampler_init_temp(0.5f));
    llama_sampler_chain_add(chat, llama_sampler_init_dist(LLAMA_DEFAULT_SEED));

    uint32_t cmd_seen = status ? __atomic_load_n(&status->cmd_seq, __ATOMIC_ACQUIRE) : 0;
    auto new_command = [&] { return status && __atomic_load_n(&status->cmd_seq, __ATOMIC_ACQUIRE) != cmd_seen; };

    unsigned long long total = 0, win_tokens = 0;
    double tps = 0, win_gen = 0;  /* generation speed: time spent producing tokens, not reading prompts */
    /* Generates an answer to a ChatML prompt, publishing every token so the dashboard streams it.
     * A status line stops as soon as a command arrives. */
    auto generate = [&](const std::string &prompt, llama_sampler *smpl, const char *label,
                        int max_tokens, bool yield_to_command) -> std::string {
        std::vector<llama_token> toks(prompt.size() + 8);
        int n = llama_tokenize(vocab, prompt.c_str(), prompt.size(), toks.data(), toks.size(), true, true);
        std::string answer;
        if (n < 0) return answer;
        toks.resize(n);
        llama_memory_clear(llama_get_memory(ctx), true);
        llama_batch batch = llama_batch_get_one(toks.data(), toks.size());
        llama_token tok;
        for (int generated = 0; generated < max_tokens; generated++) {
            if (yield_to_command && new_command()) break;
            double t0 = now_s();
            if (llama_decode(ctx, batch)) break;
            tok = llama_sampler_sample(smpl, ctx, -1);
            if (llama_vocab_is_eog(vocab, tok)) break;
            char piece[128];
            int len = llama_token_to_piece(vocab, tok, piece, sizeof piece, 0, false);
            if (len > 0) answer.append(piece, len);
            total++;
            batch = llama_batch_get_one(&tok, 1);
            if (generated > 0) {  /* the first step reads the prompt */
                win_gen += now_s() - t0;
                win_tokens++;
                if (win_gen >= 0.5) { tps = win_tokens / win_gen; win_gen = 0; win_tokens = 0; }
            }
            publish(tps, total, label, answer);
        }
        publish(tps, total, label, answer);
        return answer;
    };

    for (;;) {
        if (new_command()) {
            cmd_seen = __atomic_load_n(&status->cmd_seq, __ATOMIC_ACQUIRE);
            char command[sizeof status->command], label[sizeof status->question];
            memcpy(command, status->command, sizeof command);
            command[sizeof command - 1] = 0;
            float at[2] = { status->cmd_xy[0], status->cmd_xy[1] };
            snprintf(label, sizeof label, "Command: %s", command);
            /* Greedy and grammar-constrained: the answer is always this JSON, nothing else. */
            llama_sampler *steer = llama_sampler_chain_init(llama_sampler_chain_default_params());
            llama_sampler_chain_add(steer, llama_sampler_init_grammar(vocab, STEER_GRAMMAR, "root"));
            llama_sampler_chain_add(steer, llama_sampler_init_greedy());
            std::string answer = generate(steer_prompt(command), steer, label, 60, false);
            llama_sampler_free(steer);
            float xy[2];
            if (status && steer_target(answer, at, xy)) {
                status->target[0] = xy[0];  /* the plant checks and clamps it */
                status->target[1] = xy[1];
                __atomic_store_n(&status->target_seq, status->target_seq + 1, __ATOMIC_RELEASE);
            }
            continue;
        }
        /* Between commands the robot says how it is doing, from its live state. */
        std::string facts = status ? status_facts(status) : "Holding position.";
        generate(narrate_prompt(facts), chat, ("Status: " + facts).c_str(), 40, true);
    }
}
