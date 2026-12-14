#include "cpu_common.h"
// 1. 取指。六个函数共用同一个 CPU 结构体，cpu->pc 表示本轮要读指令的地址。
// 主要变量：读 pc、memory[]，得到 icode、ifun、rA、rB、valC、valP，停机或出错时更新 stat。
void fetch(CPU *cpu)
{
    // 从 PC 取一个字节。越界时 read_mem 返回 0 并设 ADR，先检查状态，避免把 0 当作 halt。
    unsigned byte = read_mem(cpu, cpu->pc, 1);
    if (cpu->stat != AOK) return;
    // 看 asum.yo 的 0x085：首字节 0x61 右移 4 位得到 6（运算），与 15（00001111）按位与得到 1（减法）。
    int op = cpu->icode = byte >> 4;
    int fn = cpu->ifun = byte & 15;
    // 默认只允许功能码 0。跳转和传送用 0 表示无条件，1 到 6 表示六种条件。运算有 0 到 3 四种。
    int max_fn = 0;
    if (op == I_JMP || op == I_RRMOVQ) max_fn = 6;
    if (op == I_ALU) max_fn = 3;
    // I_POPQ 是最后一个合法操作码 0xB。非法编码设 INS，主循环会跳过剩余阶段。
    if (op > I_POPQ || fn > max_fn) {
        cpu->stat = INS;
        return;
    }
    // halt 在这里停机，PC 留在原处。nop 则走到最后，PC 顺序前进一个字节。
    if (op == I_HALT) {
        cpu->stat = HLT;
        return;
    }
    // valP 先指向首字节之后，读完所有字段后，它就是顺序下一条地址。此时 pc 仍指向当前指令。
    cpu->valP = cpu->pc + 1;
    // 先清掉上条指令的寄存器编号。RNONE 的编码是 0xF，表示没有这个操作数。
    cpu->rA = cpu->rB = RNONE;
    if ((op >= I_RRMOVQ && op <= I_ALU) || op == I_PUSHQ || op == I_POPQ) {
        // valP++ 用原地址读取，再前进一字节。比如 0x96 拆出 rA=9（%r9）、rB=6（%rsi）。
        byte = read_mem(cpu, cpu->valP++, 1);
        if (cpu->stat != AOK) return;
        cpu->rA = byte >> 4;
        cpu->rB = byte & 15;
        // 两边各是一个真假值。编号为 F 与指令要求省略该寄存器必须一致，否则编码非法。
        // 含寄存器字节的指令中，irmovq 省略 rA，pushq、popq 省略 rB。
        if ((cpu->rA == RNONE) != (op == I_IRMOVQ) ||
            (cpu->rB == RNONE) != (op == I_PUSHQ || op == I_POPQ)) {
            cpu->stat = INS;
            return;
        }
    }
    if (op == I_IRMOVQ || op == I_RMMOVQ || op == I_MRMOVQ ||
        op == I_JMP || op == I_CALL) {
        // 这 8 字节可能是立即数、地址偏移或跳转目标。read_mem 按小端读取，低地址存低位。
        // 0x00a 的 call main 占 1+8 字节，valC=0x038 是入口，valP=0x013 是返回地址。
        cpu->valC = read_mem(cpu, cpu->valP, 8);
        cpu->valP += 8;
    }
}
// 2. 译码。根据编号读寄存器，同时补出汇编里没写出的隐含操作数。
// 主要变量：按 icode、rA、rB 读 reg[]，栈指令还读 reg[RSP]，得到 valA、valB。
void decode(CPU *cpu)
{
    // rA、rB 是编号，valA、valB 是其中的值。以最后一轮 subq 为例，reg[9]=1，reg[6]=1。
    // reg[RNONE] 是初始为零的占位槽。每条指令只使用它需要的字段。
    cpu->valA = cpu->reg[cpu->rA];
    cpu->valB = cpu->reg[cpu->rB];
    switch (cpu->icode) {
    case I_RET: case I_POPQ:
        // ret 和 popq 都从旧栈顶读内存。valA 留给访存，valB 交给执行阶段算新栈顶。
        cpu->valA = cpu->reg[RSP];
        cpu->valB = cpu->reg[RSP];
        break;
        // 两者都要读取旧栈顶。pushq 还保留 valA 中的源值，call 则会保存 valP。
    case I_PUSHQ: case I_CALL:
        cpu->valB = cpu->reg[RSP];
        break;
    }
}
// 3. 执行。valE 暂存计算结果，它可以是一个数、内存地址或新栈顶。
// 主要变量：根据 icode、ifun 和 valA、valB、valC 算 valE，按需读取或更新 zf、sf、of，判断条件得到 cnd。
void execute(CPU *cpu)
{
    // 无符号运算只保留低 64 位，符合机器的回绕规则。是否发生有符号溢出另看 OF。
    uint64_t a = cpu->valA, b = cpu->valB;
    switch (cpu->icode) {
    case I_JMP: case I_RRMOVQ:
        // check_cond 按 ifun 检查之前留下的条件码。jne 的 ifun=4，只有 ZF=0 才跳。
        // 跳转在更新 PC 时使用 cnd，条件传送在写回时使用 cnd。普通 rrmovq 的条件恒成立。
        cpu->cnd = check_cond(cpu, cpu->ifun);
        // 把待复制的源值传给写回阶段。跳转只用 cnd，不使用这个 valE。
        cpu->valE = a;
        break;
    case I_IRMOVQ:
        // irmovq 直接把指令里的常数传给写回。例如 0x042 给 %rsi 赋值 4。
        cpu->valE = cpu->valC;
        break;
    case I_RMMOVQ: case I_MRMOVQ:
        // 有效地址 = 基址 + 偏移。首次执行 mrmovq (%rdi),%r10，算出 0x018 + 0，数组元素要到访存时才读。
        cpu->valE = b + cpu->valC;
        break;
    case I_CALL: case I_PUSHQ:
        // 栈向低地址增长。call 或 pushq 为一个 8 字节的值腾位置，0x200 减到 0x1f8。
        cpu->valE = b - 8;
        break;
    case I_RET: case I_POPQ:
        // 弹出后栈顶加 8。旧地址还在 valA，下一阶段从旧地址读数。
        cpu->valE = b + 8;
        break;
    case I_ALU:
        // 只有 OPq 更新条件码。先清除 OF，按位与和异或保持 OF=0，加减法再单独判断。
        cpu->of = 0;
        switch (cpu->ifun) {
        case 0:
            cpu->valE = b + a;
            // 加法溢出要求两数同号、结果与 b 异号。^ 对应位不同得 1，~ 逐位取反，& 要求两条件同时成立。
            // 右移 63 位只留下最高位，因此这里只比较符号。
            cpu->of = (~(b ^ a) & (b ^ cpu->valE)) >> 63;
            break;
        case 1:
            // subq %r9,%rsi 的顺序是目的值减源值。最后一轮剩下 1 个，算出 1 − 1 = 0。
            cpu->valE = b - a;
            // 减法溢出要求 b 和 a 异号，并且结果与被减数 b 异号。例如最小有符号整数减 1 会回绕到最大值。
            cpu->of = ((b ^ a) & (b ^ cpu->valE)) >> 63;
            break;
        // andq 两位都为 1 才得 1。x & x 保留 x，并在下面更新 ZF。xorq 两位不同才得 1，x ^ x 可清零。
        case 2: cpu->valE = b & a; break;
        case 3: cpu->valE = b ^ a; break;
        }
        // ZF 回答“结果是零吗”，是就置 1。最后一次减法让 ZF=1，随后 jne 不跳。SF 取结果的最高位。
        cpu->zf = cpu->valE == 0;
        cpu->sf = cpu->valE >> 63;
        break;
    }
}
// 4. 访存。read_mem 和 write_mem 检查访问范围，越界时设 ADR，读返回 0，写入被拦截。
// 主要变量：按 icode 选地址 valE 或 valA，向 memory[] 写 valA 或 valP，或读到 valM，越界时更新 stat。
void memory_stage(CPU *cpu)
{
    switch (cpu->icode) {
    case I_CALL:
        // call 把返回地址存进栈。第一次调用将 0x013 写到 0x1f8，第二次将 0x055 写到 0x1f0。
        write_mem(cpu, cpu->valE, 8, cpu->valP);
        break;
    case I_PUSHQ: case I_RMMOVQ:
        // valE 是写到哪里，valA 是写什么。pushq %rsp 写入旧栈顶的值，地址用新栈顶。
        write_mem(cpu, cpu->valE, 8, cpu->valA);
        break;
    case I_MRMOVQ:
        // mrmovq 从算好的地址读取 8 字节。valM 保存数组元素，稍后写进目标寄存器。
        cpu->valM = read_mem(cpu, cpu->valE, 8);
        break;
    case I_POPQ: case I_RET:
        // 从旧栈顶取出 8 字节。popq 把它送给寄存器，ret 把它交给 PC。
        cpu->valM = read_mem(cpu, cpu->valA, 8);
        break;
    }
}
// 5. 写回。把本条指令产生的值写进寄存器。主循环规定访存出错后仍执行这一步，随后跳过更新 PC。
// 主要变量：根据 icode、cnd，把 valE 或 valM 写入 reg[rB]、reg[rA] 或 reg[RSP]。
void write_back(CPU *cpu)
{
    switch (cpu->icode) {
    case I_RRMOVQ:
        // 条件不成立时跳过写入，目的寄存器保留原值。
        if (cpu->cnd) cpu->reg[cpu->rB] = cpu->valE;
        break;
    case I_ALU: case I_IRMOVQ:
        // 运算结果或立即数写给 rB。比如 addq %r10,%rax 到这里才把新总和存进 %rax。
        cpu->reg[cpu->rB] = cpu->valE;
        break;
    case I_MRMOVQ:
        // mrmovq 的目的寄存器编码在 rA。写回内存读出的 valM，不能把地址 valE 当成元素。
        cpu->reg[cpu->rA] = cpu->valM;
        break;
    case I_RET: case I_CALL: case I_PUSHQ: case I_POPQ:
        // 四种栈相关指令都要更新 %rsp，先写执行阶段算出的新栈顶。
        cpu->reg[RSP] = cpu->valE;
        // popq %rsp 的两个目的地重合，后写的值生效。旧栈顶 0x1f8 存着 0x1234 时，
        // 先写 0x200，再用弹出的 0x1234 覆盖它。如果栈顶恰好存着 0x200，写反也看不出差别。
        if (cpu->icode == I_POPQ) cpu->reg[cpu->rA] = cpu->valM;
        break;
    }
}
// 6. 更新 PC。每轮选一个地址，下一轮 fetch 从那里读指令。
// 主要变量：根据 icode 和 cnd，从 valM、valC、valP 中选一个写入 pc。
void update_pc(CPU *cpu)
{
    if (cpu->icode == I_RET)
        // ret 用栈中取出的返回地址。sum 从 0x090 回到 0x055，main 再从 0x055 回到 0x013。
        cpu->pc = cpu->valM;
    else if (cpu->icode == I_CALL || (cpu->icode == I_JMP && cpu->cnd))
        // call 和成立的跳转使用指令内的目标地址。例如 0x087 的 jne 在 ZF=0 时回到 0x077。
        cpu->pc = cpu->valC;
    else
        // 普通指令和不成立的跳转顺序前进。ZF=1 时，0x087 的 jne 顺序走到 0x090。
        cpu->pc = cpu->valP;
}
