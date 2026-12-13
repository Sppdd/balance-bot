/* llmload: a real on-board AI workload. An open language model (llama.cpp, the version QNX
 * ports) generates text on every CPU at PRIO_AI_LOAD, so the robot shares its processor with
 * genuine neural-network inference instead of a synthetic busy loop. The plant starts it from
 * the dashboard; it writes its throughput and latest text to AI_STATUS for the dashboard. */
#include <chrono>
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

static const char *QUESTIONS[] = {
    "You are the vision assistant of a warehouse robot. In three sentences, describe what you "
    "would check before driving through a crowded aisle.",
    "You are a hospital delivery robot. In three sentences, explain how you yield to a nurse "
    "pushing a bed in a narrow corridor.",
    "You are a factory robot arm. In three sentences, describe what you do when a person steps "
    "into your work cell.",
    "You are a self-balancing robot. In three sentences, explain why your balance loop must "
    "always run before your AI.",
};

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
    llama_sampler_chain_add(chat, llama_sampler_init_temp(0.7f));
    llama_sampler_chain_add(chat, llama_sampler_init_dist(LLAMA_DEFAULT_SEED));

    uint32_t cmd_seen = status ? __atomic_load_n(&status->cmd_seq, __ATOMIC_ACQUIRE) : 0;
    auto new_command = [&] { return status && __atomic_load_n(&status->cmd_seq, __ATOMIC_ACQUIRE) != cmd_seen; };

    unsigned long long total = 0, win_tokens = 0;
    double tps = 0, win_t = now_s();
    /* Generates an answer to a ChatML prompt, publishing every token so the dashboard streams it.
     * A background question stops as soon as a command arrives. */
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
            if (llama_decode(ctx, batch)) break;
            tok = llama_sampler_sample(smpl, ctx, -1);
            if (llama_vocab_is_eog(vocab, tok)) break;
            char piece[128];
            int len = llama_token_to_piece(vocab, tok, piece, sizeof piece, 0, false);
            if (len > 0) answer.append(piece, len);
            total++;
            batch = llama_batch_get_one(&tok, 1);
            double t = now_s();
            if (t - win_t >= 0.5) {  /* tokens per second over the last half second */
                tps = (total - win_tokens) / (t - win_t);
                win_t = t;
                win_tokens = total;
            }
            publish(tps, total, label, answer);
        }
        publish(tps, total, label, answer);
        return answer;
    };

    for (unsigned q = 0;; ) {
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
        /* shortcut: ChatML is Qwen's chat format; another model family needs its own template. */
        generate(std::string("<|im_start|>user\n") + QUESTIONS[q] + "<|im_end|>\n<|im_start|>assistant\n",
                 chat, QUESTIONS[q], 200, true);
        q = (q + 1) % (sizeof QUESTIONS / sizeof *QUESTIONS);
    }
}
