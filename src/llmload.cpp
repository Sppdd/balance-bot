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

    llama_sampler *smpl = llama_sampler_chain_init(llama_sampler_chain_default_params());
    llama_sampler_chain_add(smpl, llama_sampler_init_top_k(40));
    llama_sampler_chain_add(smpl, llama_sampler_init_temp(0.7f));
    llama_sampler_chain_add(smpl, llama_sampler_init_dist(LLAMA_DEFAULT_SEED));

    unsigned long long total = 0, win_tokens = 0;
    double tps = 0, win_t = now_s();
    for (unsigned q = 0;; q = (q + 1) % (sizeof QUESTIONS / sizeof *QUESTIONS)) {
        /* shortcut: ChatML is Qwen's chat format; another model family needs its own template. */
        std::string prompt = std::string("<|im_start|>user\n") + QUESTIONS[q] +
                             "<|im_end|>\n<|im_start|>assistant\n";
        std::vector<llama_token> toks(prompt.size() + 8);
        int n = llama_tokenize(vocab, prompt.c_str(), prompt.size(), toks.data(), toks.size(), true, true);
        if (n < 0) { fprintf(stderr, "llmload: prompt too long\n"); return 1; }
        toks.resize(n);

        llama_memory_clear(llama_get_memory(ctx), true);
        llama_batch batch = llama_batch_get_one(toks.data(), toks.size());
        std::string answer;
        llama_token tok;
        int generated = 0;
        while (generated < 200) {
            if (llama_decode(ctx, batch)) break;
            tok = llama_sampler_sample(smpl, ctx, -1);
            if (llama_vocab_is_eog(vocab, tok)) break;
            char piece[128];
            int len = llama_token_to_piece(vocab, tok, piece, sizeof piece, 0, false);
            if (len > 0) answer.append(piece, len);
            generated++;
            total++;
            batch = llama_batch_get_one(&tok, 1);
            double t = now_s();
            if (t - win_t >= 0.5) {  /* tokens per second over the last half second */
                tps = (total - win_tokens) / (t - win_t);
                win_t = t;
                win_tokens = total;
            }
            publish(tps, total, QUESTIONS[q], answer);  /* every token, so the text streams */
        }
        publish(tps, total, QUESTIONS[q], answer);
    }
}
