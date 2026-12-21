#ifndef RDMA_HW_H
#define RDMA_HW_H

#include <ns3/rdma.h>
#include <ns3/rdma-queue-pair.h>
#include <ns3/node.h>
#include <ns3/custom-header.h>
#include "qbb-net-device.h"
#include <unordered_map>
#include <set>
#include "pint.h"

namespace ns3 {

struct RdmaInterfaceMgr{
	// The QbbDevice dev contains many qps in qpGrp
	Ptr<QbbNetDevice> dev;
	Ptr<RdmaQueuePairGroup> qpGrp;

	RdmaInterfaceMgr() : dev(NULL), qpGrp(NULL) {}
	RdmaInterfaceMgr(Ptr<QbbNetDevice> _dev){
		dev = _dev;
	}
};

class RdmaHw : public Object {
public:

	static TypeId GetTypeId (void);
	RdmaHw();

	Ptr<Node> m_node;
	DataRate m_minRate;		//< Min sending rate
	uint32_t m_mtu;
	uint32_t m_cc_mode;
	RdmaBaseline::Mode m_baselineMode = RdmaBaseline::Off;
	uint32_t m_baselineSeed = 0;
	RdmaBaseline::Experiment m_cross;
	double m_nack_interval;
	uint32_t m_chunk;
	uint32_t m_ack_interval;
	bool m_backto0;
	bool m_var_win, m_fast_react;
	bool m_rateBound;
	uint32_t m_total_pause_times; 
	uint32_t m_paused_times;
	std::vector<RdmaInterfaceMgr> m_nic; // list of running nic controlled by this RdmaHw
	std::unordered_map<uint64_t, Ptr<RdmaQueuePair> > m_qpMap; // mapping from uint64_t to qp
	std::unordered_map<uint64_t, Ptr<RdmaRxQueuePair> > m_rxQpMap; // mapping from uint64_t to rx qp
	std::unordered_map<uint32_t, std::vector<int> > m_rtTable; // map from ip address (u32) to possible ECMP port (index of dev)
	std::unordered_map<uint32_t, std::vector<int> > m_rtTable_nxthop_nvswitch; // map from ip address (u32) to possible ECMP port (index of dev) connected to nvswitch
	uint32_t m_gpus_per_server; // uesed for routing; if src and dst in the same server, then communicate by nvswitch.
	uint32_t nvls_enable;
	std::set<uint32_t> nvswitch_set;

	// qp complete callback
	typedef Callback<void, Ptr<RdmaQueuePair> > QpCompleteCallback;
	QpCompleteCallback m_qpCompleteCallback;
    typedef Callback<void, Ptr<RdmaQueuePair> > SendCompleteCallback;
    SendCompleteCallback m_sendCompleteCallback;

    // for monitor
	std::vector<uint64_t> tx_bytes; // <port_id, tx_bytes>
	std::unordered_map<uint64_t, uint32_t> qp_cnp; // key of qp ---> received cnp number
	std::vector<uint64_t> last_tx_bytes; // last sampling value <port_id, tx_bytes>
	std::unordered_map<uint64_t, uint32_t> last_qp_cnp; // last sampling value key of qp ---> received cnp number
	std::unordered_map<uint64_t, uint64_t> last_qp_rate; // last sampling value key of qp ---> sending rate
	void UpdateTxBytes(uint32_t port_id, uint64_t bytes);
	void PrintHostBW(FILE* bw_output, uint32_t bw_mon_interval);
	void PrintQPRate(FILE* rate_output);
	void PrintQPCnpNumber(FILE* cnp_output);
	uint64_t GetRdmaReorderedPackets() const { return m_rdmaReorderedPackets; }
	uint64_t GetRdmaReorderNacks() const { return m_rdmaReorderNacks; }
	uint64_t GetEecnWeightUpdates() const { return m_eecnWeightUpdates; }
	uint64_t GetEecnWindowCc() const { return m_eecnWindowCc; }
	uint64_t GetForegroundTxBytes() const { return m_foregroundTxBytes; }
	uint64_t GetStrongPathCuts() const { return m_strongPathCuts; }
	struct TemporalStats {
		uint64_t opportunities = 0, triples = 0, threeCe = 0, spaced = 0, both = 0;
		uint64_t started = 0, delayed = 0, accepted = 0, enough = 0;
	};
	const TemporalStats& GetTemporalStats() const { return m_temporal; }
	uint64_t GetBackgroundAckBytes() const { return m_backgroundAckBytes; }
	uint64_t GetBackgroundTxBytes() const { return m_backgroundTxBytes; }
	uint64_t GetForegroundDecreaseChecks() const { return m_foregroundDecreaseChecks; }
	uint64_t GetJointScaledDecreases() const { return m_jointScaledDecreases; }

	// nvls
	void enable_nvls();
	void disable_nvls();
	void add_nvswitch(uint32_t nvswitch_id);

	void SetNode(Ptr<Node> node);
	void Setup(QpCompleteCallback cb,SendCompleteCallback send_cb); // setup shared data and callbacks with the QbbNetDevice
	static uint64_t GetQpKey(uint32_t dip, uint16_t sport, uint16_t pg); // get the lookup key for m_qpMap
	Ptr<RdmaQueuePair> GetQp(uint32_t dip, uint16_t sport, uint16_t pg); // get the qp
	uint32_t GetNicIdxOfQp(Ptr<RdmaQueuePair> qp); // get the NIC index of the qp
	void AddQueuePair(uint32_t src, uint32_t dest, uint64_t tag, uint64_t size, uint16_t pg, Ipv4Address _sip, Ipv4Address _dip, uint16_t _sport, uint16_t _dport, uint32_t win, uint64_t baseRtt, Callback<void> notifyAppFinish, Callback<void> notifyAppSent); // add a new qp (new send)
	void DeleteQueuePair(Ptr<RdmaQueuePair> qp);

	Ptr<RdmaRxQueuePair> GetRxQp(uint32_t sip, uint32_t dip, uint16_t sport, uint16_t dport, uint16_t pg, bool create); // get a rxQp
	uint32_t GetNicIdxOfRxQp(Ptr<RdmaRxQueuePair> q); // get the NIC index of the rxQp
	void DeleteRxQp(uint32_t dip, uint16_t pg, uint16_t dport);

	int ReceiveUdp(Ptr<Packet> p, CustomHeader &ch);
	int ReceiveCnp(Ptr<Packet> p, CustomHeader &ch);
	int ReceiveAck(Ptr<Packet> p, CustomHeader &ch); // handle both ACK and NACK
	int Receive(Ptr<Packet> p, CustomHeader &ch); // callback function that the QbbNetDevice should use when receive packets. Only NIC can call this function. And do not call this upon PFC

	void PCIePause(uint32_t nic_idx, uint32_t qIndex);
	void PCIeResume(uint32_t nic_idx, uint32_t qIndex);
	void EnablePause();
	bool enable_pcie_pause; 

	void CheckandSendQCN(Ptr<RdmaRxQueuePair> q);
	int ReceiverCheckSeq(uint64_t seq, Ptr<RdmaRxQueuePair> q, uint32_t size);
	void AddHeader (Ptr<Packet> p, uint16_t protocolNumber);
	static uint16_t EtherToPpp (uint16_t protocol);

	void RecoverQueue(Ptr<RdmaQueuePair> qp);
	void QpComplete(Ptr<RdmaQueuePair> qp);
	void SetLinkDown(Ptr<QbbNetDevice> dev);

    int SendPacketComplete(Ptr<Packet> p, CustomHeader &ch);
    void SendComplete(Ptr<RdmaQueuePair> qp);

    // call this function after the NIC is setup
	void AddTableEntry(Ipv4Address &dstAddr, uint32_t intf_idx, bool is_nvswitch);
	void ClearTable();
	void RedistributeQp();

	Ptr<Packet> GetNxtPacket(Ptr<RdmaQueuePair> qp); // get next packet to send, inc snd_nxt
	void PktSent(Ptr<RdmaQueuePair> qp, Ptr<Packet> pkt, Time interframeGap);
	void UpdateNextAvail(Ptr<RdmaQueuePair> qp, Time interframeGap, uint32_t pkt_size);
	void ChangeRate(Ptr<RdmaQueuePair> qp, DataRate new_rate);
	/******************************
	 * Mellanox's version of DCQCN
	 *****************************/
	double m_g; //feedback weight
	double m_rateOnFirstCNP; // the fraction of line rate to set on first CNP
	bool m_EcnClampTgtRate;
	double m_rpgTimeReset;
	double m_rateDecreaseInterval;
	uint32_t m_rpgThreshold;
	double m_alpha_resume_interval;
	DataRate m_rai;		//< Rate of additive increase
	DataRate m_rhai;		//< Rate of hyper-additive increase

	// the Mellanox's version of alpha update:
	// every fixed time slot, update alpha.
	void UpdateAlphaMlx(Ptr<RdmaQueuePair> q);
	void ScheduleUpdateAlphaMlx(Ptr<RdmaQueuePair> q);

	// Mellanox's version of CNP receive
	void cnp_received_mlx(Ptr<RdmaQueuePair> q, double decreaseScale = 1.0);

	// Mellanox's version of rate decrease
	// It checks every m_rateDecreaseInterval if CNP arrived (m_decrease_cnp_arrived).
	// If so, decrease rate, and reset all rate increase related things
	void CheckRateDecreaseMlx(Ptr<RdmaQueuePair> q);
	void ScheduleDecreaseRateMlx(Ptr<RdmaQueuePair> q, uint32_t delta);

	// Mellanox's version of rate increase
	void RateIncEventTimerMlx(Ptr<RdmaQueuePair> q);
	void RateIncEventMlx(Ptr<RdmaQueuePair> q);
	void FastRecoveryMlx(Ptr<RdmaQueuePair> q);
	void ActiveIncreaseMlx(Ptr<RdmaQueuePair> q);
	void HyperIncreaseMlx(Ptr<RdmaQueuePair> q);

	/***********************
	 * High Precision CC
	 ***********************/
	double m_targetUtil;
	double m_utilHigh;
	uint32_t m_miThresh;
	bool m_multipleRate;
	bool m_sampleFeedback; // only react to feedback every RTT, or qlen > 0
	void HandleAckHp(Ptr<RdmaQueuePair> qp, Ptr<Packet> p, CustomHeader &ch);
	void UpdateRateHp(Ptr<RdmaQueuePair> qp, Ptr<Packet> p, CustomHeader &ch, bool fast_react);
	void UpdateRateHpTest(Ptr<RdmaQueuePair> qp, Ptr<Packet> p, CustomHeader &ch, bool fast_react);
	void FastReactHp(Ptr<RdmaQueuePair> qp, Ptr<Packet> p, CustomHeader &ch);

	/**********************
	 * TIMELY
	 *********************/
	double m_tmly_alpha, m_tmly_beta;
	uint64_t m_tmly_TLow, m_tmly_THigh, m_tmly_minRtt;
	void HandleAckTimely(Ptr<RdmaQueuePair> qp, Ptr<Packet> p, CustomHeader &ch);
	void UpdateRateTimely(Ptr<RdmaQueuePair> qp, Ptr<Packet> p, CustomHeader &ch, bool us);
	void FastReactTimely(Ptr<RdmaQueuePair> qp, Ptr<Packet> p, CustomHeader &ch);

	/**********************
	 * DCTCP
	 *********************/
	DataRate m_dctcp_rai;
	void HandleAckDctcp(Ptr<RdmaQueuePair> qp, Ptr<Packet> p, CustomHeader &ch);

	/*********************
	 * HPCC-PINT
	 ********************/
	uint32_t pint_smpl_thresh;
	void SetPintSmplThresh(double p);
	void HandleAckHpPint(Ptr<RdmaQueuePair> qp, Ptr<Packet> p, CustomHeader &ch);
	void UpdateRateHpPint(Ptr<RdmaQueuePair> qp, Ptr<Packet> p, CustomHeader &ch, bool fast_react);

private:
	bool m_rdmaReorderPackets;
	bool m_eecnEnabled = false;
	bool m_eecnEwma = false;
	uint32_t m_eecnJoint = 0;
	uint32_t m_temporalStride = 1;
	TemporalStats m_temporal;
	double m_fixedDecreaseScale = 1.0;
	uint64_t m_foregroundTxBytes = 0;
	uint64_t m_strongPathCuts = 0;
	uint64_t m_backgroundAckBytes = 0, m_backgroundTxBytes = 0;
	uint64_t m_foregroundDecreaseChecks = 0;
	uint64_t m_jointScaledDecreases = 0;
	uint32_t m_eecnAblation = 0;
	uint32_t m_eecnWindowNs = 16000;
	uint64_t m_eecnWeightUpdates = 0, m_eecnWindowCc = 0;
	Time m_rdmaReorderGrace;
	uint64_t m_rdmaReorderedPackets = 0;
	uint64_t m_rdmaReorderNacks = 0;

	bool UseReorderBuffer(uint32_t src, uint32_t dst) const;
	void ReceiveReorderedPacket(Ptr<RdmaRxQueuePair> qp, const CustomHeader &ch,
			uint32_t size, uint8_t ecn, Ptr<const Packet> packet);
	void ReorderGapTimeout(Ptr<RdmaRxQueuePair> qp, CustomHeader ch);
	void SendRxResponse(Ptr<RdmaRxQueuePair> qp, const CustomHeader &ch,
			bool nack, uint8_t ecn, Ptr<const Packet> feedback = nullptr);
};

} /* namespace ns3 */

#endif /* RDMA_HW_H */
