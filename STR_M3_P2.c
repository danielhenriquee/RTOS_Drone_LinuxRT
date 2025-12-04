/*
 Trabalho M3 - Sistemas em Tempo Real
 Temática 1: Autopiloto de Drone - Com servidor periódico para tarefas aperiódicas
 Autores: Daniel Henrique da Silva e Milene Emmel Rovedder
*/

#define _GNU_SOURCE
#include <pthread.h>
#include <sched.h>
#include <stdbool.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define FUS_T_MS 5 // Período da FUS_IMU em milissegundos

// Carga de trabalho simulada (WCET) em microssegundos
#define WCET_FUS_IMU_US  1000
#define WCET_CTRL_ATT_US  800
#define WCET_NAV_PLAN_US 3500 // Maior que o budget do servidor (3ms) -> Será fatiada

// Configuração do Servidor periódico -> Ts = 20ms, Cs = 3ms. 
// Como o WCET da Nav é 3.5ms e o budget é 3ms, ela será fatiada em 2 ciclos.
#define SERVER_PERIOD_NS (20L * 1000000L) // Ts do servidor
#define SERVER_BUDGET_NS (3L * 1000000L)  // Cs do servidor (Orçamento)

// Struct para simular o estado (orientação) do drone
typedef struct {
    float roll, pitch, yaw;
} state_t;
static state_t g_state = {0};

// Sincronização (pthreads)
static pthread_mutex_t xStateMutex = PTHREAD_MUTEX_INITIALIZER;

// Sincronização FUS -> CTRL (Substitui TaskNotify)
static pthread_mutex_t ctrl_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  ctrl_cond  = PTHREAD_COND_INITIALIZER;
static bool ctrl_ready = false;

// Captura tempo em US (microssegundos) para log
long long get_time_us() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (ts.tv_sec * 1000000LL) + (ts.tv_nsec / 1000LL);
}

// Soma nanossegundos a um timespec
static void timespec_add_ns(struct timespec *t, long ns) {
    t->tv_nsec += ns;
    while (t->tv_nsec >= 1000000000L) {
        t->tv_nsec -= 1000000000L;
        t->tv_sec += 1;
    }
}

// Função para simular carga de trabalho (WCET) de forma previsível
static void cpu_tight_loop_us(long us) {
    struct timespec start, now;
    clock_gettime(CLOCK_MONOTONIC, &start);
    long elapsed_ns = 0;
    long target_ns = us * 1000;
    
    do {
        clock_gettime(CLOCK_MONOTONIC, &now);
        elapsed_ns = (now.tv_sec - start.tv_sec) * 1000000000L + (now.tv_nsec - start.tv_nsec);
    } while (elapsed_ns < target_ns);
}

typedef void (*job_func_t)(void *arg);

typedef struct job {
    int id;
    long total_cost_us;     // Custo total
    long remaining_cost_us; // Quanto falta executar
    struct job *next;
} job_t;

static job_t *queue_head = NULL;
static job_t *queue_tail = NULL;
static pthread_mutex_t queue_mutex = PTHREAD_MUTEX_INITIALIZER;

// Enfileira um job (chamado pela Main ao digitar comando)
void enqueue_job(int id, long cost_us) {
    job_t *j = malloc(sizeof(job_t));
    j->id = id;
    j->total_cost_us     = cost_us; // Custo total
    j->remaining_cost_us = cost_us; // Inicialmente, falta todo o custo
    j->next = NULL;

    pthread_mutex_lock(&queue_mutex);
    if (queue_tail)
        queue_tail->next = j;
    else
        queue_head = j;
    queue_tail = j;
    pthread_mutex_unlock(&queue_mutex);
    printf("[%lld] [INPUT] Tarefa NAV_PLAN #%d entrou na fila (Custo: %.2f ms)\n", get_time_us(), id, (double)cost_us/1000.0);
}

// Retira um job da fila (usado pelo servidor)
job_t *dequeue_job(void) {
    job_t *j = queue_head;
    if (!j) return NULL;
    queue_head = j->next;
    if (!queue_head) queue_tail = NULL;
    return j;
}

long job_nav_plan(job_t *job, long run_ns) {
    struct timespec t1, t2;
    
    // Medição tempo real ANTES
    clock_gettime(CLOCK_MONOTONIC, &t1);
    
    // Executa a carga (simula processamento de NAV_PLAN)
    cpu_tight_loop_us(run_ns / 1000);
    
    // Medição tempo real DEPOIS
    clock_gettime(CLOCK_MONOTONIC, &t2);
    
    // Calcula Delta T real
    long dt_ns = (t2.tv_sec - t1.tv_sec) * 1000000000L + (t2.tv_nsec - t1.tv_nsec);
    
    // A própria tarefa desconta do seu "trabalho restante"
    job->remaining_cost_us -= (dt_ns / 1000);
    
    return dt_ns; // Retorna o custo para o servidor descontar do orçamento
}

// Fusão de sensores - Periódica (T = 5ms, D = 5ms, C = 0,8ms)
void *task_fus_imu(void *arg) {
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    long period_ns = FUS_T_MS * 1000000L;

    while (1) {
        // Define próxima ativação (Periodicidade estrita)
        timespec_add_ns(&next, period_ns);
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        
        // Acesso ao recurso compartilhado (g_state) - Uso do Mutex para simular bloqueio
        pthread_mutex_lock(&xStateMutex);
        // Simulação rápida de filtro
        g_state.roll  += 0.1f;
        g_state.pitch += 0.05f;
        g_state.yaw   += 0.01f;
        pthread_mutex_unlock(&xStateMutex);

        // Carga de trabalho (1ms)
        cpu_tight_loop_us(WCET_FUS_IMU_US);

        // Notifica CTRL_ATT (Simula xTaskNotifyGive)
        pthread_mutex_lock(&ctrl_mutex);
        ctrl_ready = true;
        pthread_cond_signal(&ctrl_cond);
        pthread_mutex_unlock(&ctrl_mutex);
    }
    return NULL;
}

// Controle de altitude - Ativada pela FUS_IMU (D = 5ms, C = 0,8ms)
void *task_ctrl_att(void *arg) {
    while (1) {
        // Espera notificação da FUS (Simula ulTaskNotifyTake)
        pthread_mutex_lock(&ctrl_mutex);
        while (!ctrl_ready) {
            pthread_cond_wait(&ctrl_cond, &ctrl_mutex);
        }
        ctrl_ready = false;
        pthread_mutex_unlock(&ctrl_mutex);

        // Acesso ao recurso e controle
        pthread_mutex_lock(&xStateMutex);
        volatile float r = g_state.roll;
        (void)r;
        pthread_mutex_unlock(&xStateMutex);

        // Carga de trabalho (0.8ms)
        cpu_tight_loop_us(WCET_CTRL_ATT_US);
    }
    return NULL;
}

typedef struct {
    long period_ns; // Ts
    long budget_ns; // Cs
} server_params_t;

void *server_thread(void *arg) {
    server_params_t *params = (server_params_t*)arg;
    long Ts = params->period_ns;
    long Cs = params->budget_ns;

    job_t *current_job = NULL; // Mantém o job atual se ele for interrompido

    struct timespec next_release;
    clock_gettime(CLOCK_MONOTONIC, &next_release);

    printf("[%lld] [SERVER] Iniciado (Ts: %ld ms, Cs: %ld ms)\n", get_time_us(), Ts/1000000, Cs/1000000);

    while (1) {
        // Define o momento da próxima ativação
        timespec_add_ns(&next_release, Ts);

        // Renova o orçamento (3ms)
        long consumed_ns = 0; 

        if (current_job) {
            if (current_job) {
             printf("[%lld] [SERVER] Retomando Tarefa #%d (Custo: %.2f ms | Budget: %.2f ms)\n", 
                    get_time_us(), 
                    current_job->id, 
                    (double)current_job->remaining_cost_us/1000.0,
                    (double)Cs/1000000.0); // Adicionado aqui
            }
        }

        // Enquanto tiver orçamento
        while (consumed_ns < Cs) {

            // Se não está processando nada, busca na fila
            if (!current_job) {
                // Pega um job, se existir (Região Crítica da Fila)
                pthread_mutex_lock(&queue_mutex);
                current_job = dequeue_job();
                pthread_mutex_unlock(&queue_mutex);
                
                if (current_job) { // Início da execução de um novo job
                    double budget_disp_ms = (double)(Cs - consumed_ns) / 1000000.0; // Cálculo orçamento disponível
                    printf("[%lld] [SERVER] Iniciando Tarefa #%d (Custo: %.2f ms | Budget: %.2f ms)\n", 
                           get_time_us(), 
                           current_job->id, 
                           (double)current_job->remaining_cost_us/1000.0,
                           budget_disp_ms);
                } else {
                    break; // Fila vazia
                }
            }

            // Lógica do Slicing
            long job_rem_ns = current_job->remaining_cost_us * 1000;
            long budget_rem_ns = Cs - consumed_ns;

            // Roda o menor tempo entre: o que a tarefa precisa X o que tem de budget
            long run_ns = (job_rem_ns < budget_rem_ns) ? job_rem_ns : budget_rem_ns;
            
            // Executa a tarefa (NAV_PLAN) por run_ns
            long spent_ns = job_nav_plan(current_job, run_ns);
            
            // Atualiza orçamento consumido
            consumed_ns += spent_ns;

            // Verifica status
            if (current_job->remaining_cost_us <= 0) {
                double budget_left = (double)(Cs - consumed_ns) / 1000000.0;

                // Garante que não mostre negativo por erro de arredondamento
                if(budget_left < 0) budget_left = 0;

                printf("[%lld] [SERVER] Tarefa #%d concluída. (Budget restante: %.2f ms)\n", 
                       get_time_us(), current_job->id, budget_left);

                free(current_job);
                current_job = NULL; 
            } else {
                // Se ainda tem custo, verifica se estourou orçamento
                if (consumed_ns >= Cs) {
                    printf("[%lld] [SERVER] Orçamento esgotado! Tarefa #%d pausada (Custo restante: %.2f ms)\n", get_time_us(), current_job->id, (double)current_job->remaining_cost_us/1000.0);
                    break;
                }
            }
        }
        // Dorme até o próximo ciclo
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_release, NULL);

    }
    return NULL;
}

// Função principal: executada apenas uma vez para configurar e iniciar o sistema.
int main(void) {
    pthread_t th_server, th_fus, th_ctrl;
    pthread_attr_t attr;
    struct sched_param sp;

    // Configuração de Prioridades (SCHED_FIFO) - Requer rodar com 'sudo'
    pthread_attr_init(&attr);
    pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
    
    if(pthread_attr_setschedpolicy(&attr, SCHED_FIFO) != 0) {
        printf("ERRO: Não foi possível definir SCHED_FIFO. Rode com 'sudo'.\n");
    }

    // Cria FUS_IMU e CTRL_ATT
    sp.sched_priority = 50;
    pthread_attr_setschedparam(&attr, &sp);
    pthread_create(&th_fus,  &attr, task_fus_imu,  NULL);
    pthread_create(&th_ctrl, &attr, task_ctrl_att, NULL);

    // Cria Servidor periódico
    static server_params_t server_p = { SERVER_PERIOD_NS, SERVER_BUDGET_NS };
    sp.sched_priority = 60; // Prioridade do servidor
    pthread_attr_setschedparam(&attr, &sp);
    pthread_create(&th_server, &attr, server_thread, &server_p);

    pthread_attr_destroy(&attr);

    // Loop principal (Substitui touchpads)
    printf("==== [DRONE] SERVIDOR PERIÓDICO ====\n");
    printf("Comandos: [N] NAV_PLAN | [P] 5 Tarefas | [Q] Sair\n");

    char cmd;
    int id_counter = 1;

    while (1) {
        if (scanf(" %c", &cmd) != 1) break;

        if (cmd == 'n' || cmd == 'N') {
            enqueue_job(id_counter++, WCET_NAV_PLAN_US);
        } 
        else if (cmd == 'p' || cmd == 'P') { // Adiciona 5 tarefas de uma vez
            for (int i = 0; i < 5; i++) {
                enqueue_job(id_counter++, WCET_NAV_PLAN_US);
            }
        }
        else if (cmd == 'q' || cmd == 'Q') { // Sair
            break;
        }
    }

    return 0;
}